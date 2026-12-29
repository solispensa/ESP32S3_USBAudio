/**
 * ESP32-S3 Universal UAC1 USB Audio Bridge (v2.0)
 *
 * Receives UAC1 audio from class-compliant USB microphones, wireless
 * microphone receivers (Hollyland, DJI, Røde, etc.), and USB audio
 * interfaces via USB Host, applies live routing/DSP/volume control,
 * and outputs analog audio through a PCM5102 I2S DAC.
 *
 * Required Libraries (Arduino Library Manager):
 * - ESP32_USB_STREAM (by Espressif)
 * - Adafruit GFX Library   (only if ENABLE_OLED = 1)
 * - Adafruit SSD1306       (only if ENABLE_OLED = 1)
 *
 * IMPORTANT FOR ARDUINO IDE TOOLS MENU:
 * -> Board:            "ESP32S3 Dev Module"
 * -> USB Mode:         "Hardware CDC and JTAG" (CRITICAL: do NOT use TinyUSB)
 * -> PSRAM:            "Disabled"
 * -> Flash Mode:       "QIO 80MHz"
 * -> Partition Scheme: "Default 4MB" or "Huge APP (3MB No OTA)"
 * -> Core Debug Level: "None" (or "Verbose" for descriptor debugging)
 *
 * Hardware Map:
 * [I2S PCM5102 DAC]
 * BCLK -> GPIO 16
 * LRC  -> GPIO 17
 * DOUT -> GPIO 18
 * SCK  -> GND (required for internal PLL)
 *
 * [I2C OLED 128x32]
 * SDA -> GPIO 8
 * SCL -> GPIO 9
 *
 * [Controls]
 * MUTE BTN     -> GPIO 4  (to GND, internal pull-up)
 * MODE/HPF BTN -> GPIO 5  (to GND, internal pull-up; short=route, long=HPF)
 * VOLUME POT   -> GPIO 7  (ADC1_CH6, center wiper)
 *
 * [USB OTG Host (to USB-C mic / receiver / UAC1 interface)]
 * D-   -> GPIO 19
 * D+   -> GPIO 20
 * VBUS -> 5V
 *
 * Latency Budget (optimized at 48 kHz):
 *   USB frame:    1.0ms  (USB Full-Speed, unavoidable)
 *   StreamBuffer: 0.1ms  (minimal software overhead)
 *   I2S DMA:      2.0ms  (3x48 frames triple-buffer)
 *   PCM5102:      0.4ms  (internal oversampling filter)
 *   ---------------------------------
 *   ESP32 total: ~3.5ms
 */

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

// =====================================================================
//  COMPILE-TIME FEATURE FLAGS (set to 0 for minimal hardware builds)
// =====================================================================
#define ENABLE_OLED 1          // 1 = 128x32 SSD1306 I2C OLED, 0 = headless
#define ENABLE_CONTROLS 1      // 1 = pot + buttons, 0 = fixed volume/defaults
#define DEFAULT_VOLUME_PCT 100 // Used when ENABLE_CONTROLS == 0

#if ENABLE_OLED
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>
#endif

// ESP32_USB_STREAM: Arduino wrapper for USB Host UAC1
#include "USB_STREAM.h"

// ESP-IDF low-level I2S driver for precise DMA & dynamic clock control
#include <driver/i2s_std.h>

// FreeRTOS StreamBuffer for lock-free audio transfer
#include <freertos/stream_buffer.h>

// =====================================================================
//  PIN DEFINITIONS
// =====================================================================
#define I2S_BCLK 16
#define I2S_LRC 17
#define I2S_DOUT 18

#define I2C_SDA 8
#define I2C_SCL 9

#define BTN_MUTE 4
#define BTN_AUX 5
#define POT_VOL 7

// =====================================================================
//  USB AUDIO & DSP CONFIGURATION
// =====================================================================

// Universal UAC1 wildcards auto-negotiate mono/stereo, 8/16/24-bit,
// and any sample rate up to 48 kHz supported by the connected device.
#define USB_PREF_CHANNELS UAC_CH_ANY
#define USB_PREF_BIT_DEPTH UAC_BITS_ANY
#define USB_PREF_SAMPLE_RATE UAC_FREQUENCY_ANY

#define DEFAULT_I2S_SAMPLE_RATE 48000
#define HPF_CUTOFF_HZ 80.0f

// =====================================================================
//  LOW-LATENCY BUFFER CONFIGURATION
// =====================================================================

// USB mic internal ring buffer (inside USB_STREAM library).
// Must exceed mic_min_bytes (= ch * rate/1000 * bytes * 16ms).
// Max UAC1 Full-Speed 48kHz/24-bit/2ch = 4608 B; 16384 B covers all devices.
#define USB_MIC_BUF_SIZE 16384

// FreeRTOS StreamBuffer between USB callback and I2S output task.
// Multiple of 4 bytes (16-bit stereo frame); absorbs 16ms USB bursts (3072 B
// at 48kHz stereo) while keeping steady-state latency low via STREAM_TRIGGER.
#define STREAM_BUF_SIZE 8192
#define STREAM_TRIGGER 192 // Wake I2S task after 1ms of 48kHz stereo data

// I2S DMA: 3 descriptors x 48 frames = 3ms total (~1ms per buffer at 48kHz).
// Triple-buffering: while DMA sends buffer A, CPU fills B, C is standby.
#define I2S_DMA_DESC_NUM 3
#define I2S_DMA_FRAME_NUM 48

#define MAX_UAC_FORMATS 32

// =====================================================================
//  ROUTING MODES
// =====================================================================
enum RoutingMode : uint8_t {
  ROUTE_STEREO = 0,
  ROUTE_DUAL_MONO = 1,
  ROUTE_LEFT_ONLY = 2,
  ROUTE_RIGHT_ONLY = 3,
  ROUTE_COUNT = 4
};

static const char *routingShortName(RoutingMode mode) {
  switch (mode) {
  case ROUTE_STEREO:
    return "ST";
  case ROUTE_DUAL_MONO:
    return "MO";
  case ROUTE_LEFT_ONLY:
    return "L>";
  case ROUTE_RIGHT_ONLY:
    return "R>";
  default:
    return "ST";
  }
}

static const char *routingFullName(RoutingMode mode) {
  switch (mode) {
  case ROUTE_STEREO:
    return "Stereo";
  case ROUTE_DUAL_MONO:
    return "DualMono";
  case ROUTE_LEFT_ONLY:
    return "Left->LR";
  case ROUTE_RIGHT_ONLY:
    return "Right->LR";
  default:
    return "Stereo";
  }
}

// =====================================================================
//  GLOBALS
// =====================================================================
#if ENABLE_OLED
Adafruit_SSD1306 display(128, 32, &Wire, -1);
bool oledReady = false;
#endif

USB_STREAM *usb = nullptr;
i2s_chan_handle_t tx_chan = nullptr;
StreamBufferHandle_t audioStream = nullptr;

volatile bool muted = false;
volatile float currentGain = DEFAULT_VOLUME_PCT / 100.0f;
volatile int lastVol = DEFAULT_VOLUME_PCT;
volatile bool displayDirty = true;

// Routing & DSP state
volatile RoutingMode routingMode = ROUTE_STEREO;
volatile bool hpfEnabled = false;
volatile float hpfAlpha = 0.9896f;
volatile bool hpfResetNeeded = false;

// Connection & negotiated format state
volatile bool usbConnected = false;
volatile unsigned long lastAudioRxTime = 0;
volatile uint8_t activeChannels = 2;
volatile uint16_t activeBitDepth = 16;
volatile uint32_t activeSampleRate = DEFAULT_I2S_SAMPLE_RATE;
volatile uint32_t currentI2sSampleRate = DEFAULT_I2S_SAMPLE_RATE;
volatile uint32_t pendingSampleRate = 0;

// Stereo peak levels & clip indicator
volatile int16_t peakL = 0;
volatile int16_t peakR = 0;
volatile unsigned long clipHoldUntil = 0;

// Static format cache (avoids large allocations on the 3 KB USB task stack)
static uac_frame_size_t uacFormatCache[MAX_UAC_FORMATS];
volatile size_t uacFormatCount = 0;
volatile size_t uacActiveFormatIdx = 0;
volatile bool dumpDeviceReport = false;

// Volume pot EMA filter state
float smoothedVol = 0.0f;
bool volInitialized = false;

// =====================================================================
//  DSP HELPERS
// =====================================================================

static void updateHpfCoeff(uint32_t sampleRate) {
  if (sampleRate < 8000)
    return;
  const float rc = 1.0f / (2.0f * 3.14159265f * HPF_CUTOFF_HZ);
  const float dt = 1.0f / (float)sampleRate;
  hpfAlpha = rc / (rc + dt);
}

static inline int16_t safeAbs16(int16_t v) {
  return (v == -32768) ? 32767 : (v < 0 ? -v : v);
}

static inline int16_t applyGainAndSoftLimit(int16_t sample, float gain,
                                            bool &clipped) {
  int32_t s = (int32_t)((float)sample * gain);
  int32_t mag = (s < 0) ? -s : s;
  if (mag >= 32000) {
    clipped = true;
  }
  // Smooth hyperbolic soft-limiter knee above 29500 (~ -0.9 dBFS)
  if (mag > 29500) {
    int32_t excess = mag - 29500;
    int32_t limited =
        29500 + (int32_t)(((int64_t)3267 * excess) / (excess + 3267));
    s = (s < 0) ? -limited : limited;
  }
  if (s > 32767)
    s = 32767;
  if (s < -32768)
    s = -32768;
  return (int16_t)s;
}

// =====================================================================
//  USB STATE CALLBACK (runs in USB Host task context - keep fast!)
// =====================================================================

static void onUsbStateChange(usb_stream_state_t event, void *arg) {
  (void)arg;
  if (event == STREAM_CONNECTED) {
    usbConnected = true;

    size_t listSize = 0;
    size_t curIdx = 0;
    if (uac_frame_size_list_get(STREAM_UAC_MIC, NULL, &listSize, &curIdx) ==
            ESP_OK &&
        listSize > 0) {
      if (listSize <= MAX_UAC_FORMATS) {
        uac_frame_size_list_get(STREAM_UAC_MIC, uacFormatCache, &listSize,
                                &curIdx);
        uacFormatCount = listSize;
      } else {
        // Heap-allocate when a device advertises more than MAX_UAC_FORMATS
        // entries because usb_stream.c copies all frame_num entries.
        uac_frame_size_t *tmp =
            (uac_frame_size_t *)malloc(listSize * sizeof(uac_frame_size_t));
        if (tmp != nullptr) {
          if (uac_frame_size_list_get(STREAM_UAC_MIC, tmp, &listSize,
                                      &curIdx) == ESP_OK) {
            memcpy(uacFormatCache, tmp,
                   MAX_UAC_FORMATS * sizeof(uac_frame_size_t));
            uacFormatCount = MAX_UAC_FORMATS;
          }
          free(tmp);
        }
      }

      if (uacFormatCount > 0) {
        size_t activeIdx = (curIdx < uacFormatCount) ? curIdx : 0;
        uacActiveFormatIdx = activeIdx;

        const uac_frame_size_t &fmt = uacFormatCache[activeIdx];
        activeChannels = (fmt.ch_num == 1 || fmt.ch_num == 2) ? fmt.ch_num : 2;
        if (fmt.bit_resolution == 8 || fmt.bit_resolution == 16 ||
            fmt.bit_resolution == 24) {
          activeBitDepth = fmt.bit_resolution;
        }
        if (fmt.samples_frequence >= 8000 && fmt.samples_frequence <= 96000) {
          activeSampleRate = fmt.samples_frequence;
          if (fmt.samples_frequence != currentI2sSampleRate) {
            pendingSampleRate = fmt.samples_frequence;
          }
        }
      }
    }

    dumpDeviceReport = true;
    displayDirty = true;
  } else if (event == STREAM_DISCONNECTED) {
    usbConnected = false;
    peakL = 0;
    peakR = 0;
    clipHoldUntil = 0;
    uacFormatCount = 0;
    displayDirty = true;
  }
}

// =====================================================================
//  USB AUDIO CALLBACK (runs in USB Host task context - MUST NOT BLOCK)
// =====================================================================

static void micCallback(mic_frame_t *frame, void *user_arg) {
  (void)user_arg;
  if (frame == NULL || frame->data == NULL || frame->data_bytes == 0)
    return;

  lastAudioRxTime = millis();

  // Safety net: keep active format & I2S sample rate synced with live frames
  if (frame->samples_frequence >= 8000 && frame->samples_frequence <= 96000) {
    if (frame->samples_frequence != activeSampleRate) {
      activeSampleRate = frame->samples_frequence;
      displayDirty = true;
    }
    if (frame->samples_frequence != currentI2sSampleRate) {
      pendingSampleRate = frame->samples_frequence;
    }
  }
  if (frame->bit_resolution == 8 || frame->bit_resolution == 16 ||
      frame->bit_resolution == 24) {
    if (frame->bit_resolution != activeBitDepth) {
      activeBitDepth = frame->bit_resolution;
      displayDirty = true;
    }
  }

  uint32_t ch = activeChannels;
  if (ch != 1 && ch != 2) {
    ch = 2;
  }
  uint32_t bits = frame->bit_resolution;

  // Static output buffer for normalized 16-bit Stereo PCM (1024 stereo frames)
  static int16_t outSamples[2048];
  static float hpfPrevInL = 0.0f;
  static float hpfPrevOutL = 0.0f;
  static float hpfPrevInR = 0.0f;
  static float hpfPrevOutR = 0.0f;

  if (hpfResetNeeded) {
    hpfPrevInL = 0.0f;
    hpfPrevOutL = 0.0f;
    hpfPrevInR = 0.0f;
    hpfPrevOutR = 0.0f;
    hpfResetNeeded = false;
  }

  const bool doHpf = hpfEnabled;
  const float alpha = hpfAlpha;
  const RoutingMode mode = routingMode;
  const float gain = currentGain;

  int outIndex = 0;
  int16_t localPeakL = 0;
  int16_t localPeakR = 0;
  bool clipped = false;

  int numFrames = 0;
  if (bits == 8) {
    numFrames = frame->data_bytes / ch;
  } else if (bits == 16) {
    numFrames = frame->data_bytes / (2 * ch);
  } else if (bits == 24) {
    numFrames = frame->data_bytes / (3 * ch);
  } else {
    return; // Unsupported bit depth
  }

  const uint8_t *in8 = (const uint8_t *)frame->data;
  const int16_t *in16 = (const int16_t *)frame->data;

  for (int i = 0; i < numFrames && outIndex <= 2046; i++) {
    int16_t L = 0;
    int16_t R = 0;

    if (bits == 8) {
      // UAC1 8-bit PCM is unsigned (0..255, center 128)
      L = (int16_t)(((int)in8[i * ch] - 128) << 8);
      R = (ch == 2) ? (int16_t)(((int)in8[i * ch + 1] - 128) << 8) : L;
    } else if (bits == 16) {
      L = in16[i * ch];
      R = (ch == 2) ? in16[i * ch + 1] : L;
    } else {
      // 24-bit Little Endian: take top 16 bits (Mid and MSB)
      uint32_t base = (uint32_t)i * ch * 3;
      L = (int16_t)(in8[base + 1] | (in8[base + 2] << 8));
      R = (ch == 2) ? (int16_t)(in8[base + 4] | (in8[base + 5] << 8)) : L;
    }

    // Channel routing
    switch (mode) {
    case ROUTE_DUAL_MONO: {
      int16_t mono = (int16_t)(((int32_t)L + (int32_t)R) >> 1);
      L = mono;
      R = mono;
      break;
    }
    case ROUTE_LEFT_ONLY:
      R = L;
      break;
    case ROUTE_RIGHT_ONLY:
      L = R;
      break;
    case ROUTE_STEREO:
    default:
      break;
    }

    // Optional 1st-order 80 Hz High-Pass Filter
    if (doHpf) {
      float inL = (float)L;
      float inR = (float)R;
      float outL = alpha * (hpfPrevOutL + inL - hpfPrevInL);
      float outR = alpha * (hpfPrevOutR + inR - hpfPrevInR);
      hpfPrevInL = inL;
      hpfPrevOutL = outL;
      hpfPrevInR = inR;
      hpfPrevOutR = outR;
      if (outL > 32767.0f)
        outL = 32767.0f;
      if (outL < -32768.0f)
        outL = -32768.0f;
      if (outR > 32767.0f)
        outR = 32767.0f;
      if (outR < -32768.0f)
        outR = -32768.0f;
      L = (int16_t)outL;
      R = (int16_t)outR;
    }

    // Pre-gain clip check & stereo VU tracking
    int16_t absL = safeAbs16(L);
    int16_t absR = safeAbs16(R);
    if (absL >= 32000 || absR >= 32000) {
      clipped = true;
    }
    if (absL > localPeakL)
      localPeakL = absL;
    if (absR > localPeakR)
      localPeakR = absR;

    // Apply digital gain + soft limiter
    outSamples[outIndex++] = applyGainAndSoftLimit(L, gain, clipped);
    outSamples[outIndex++] = applyGainAndSoftLimit(R, gain, clipped);
  }

  if (localPeakL > peakL)
    peakL = localPeakL;
  if (localPeakR > peakR)
    peakR = localPeakR;
  if (clipped) {
    clipHoldUntil = millis() + 800;
  }

  if (muted || outIndex == 0 || audioStream == nullptr)
    return;

  // Push normalized 16-bit Stereo data to I2S task (non-blocking)
  xStreamBufferSend(audioStream, outSamples, outIndex * sizeof(int16_t), 0);
}

// =====================================================================
//  I2S OUTPUT TASK (pinned to Core 1 - highest priority)
// =====================================================================

void i2sOutputTask(void *param) {
  (void)param;
  const int INPUT_BUF_SIZE = 192 * 5; // 960 bytes (5ms at 48kHz stereo)
  uint8_t inputBuf[INPUT_BUF_SIZE];

  for (;;) {
    // Thread-safe dynamic sample-rate reconfiguration
    uint32_t reqRate = pendingSampleRate;
    if (reqRate != 0) {
      if (reqRate >= 8000 && reqRate <= 96000 &&
          reqRate != currentI2sSampleRate && tx_chan != nullptr) {
        i2s_channel_disable(tx_chan);
        i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(reqRate);
        if (i2s_channel_reconfig_std_clock(tx_chan, &clk_cfg) == ESP_OK) {
          currentI2sSampleRate = reqRate;
          updateHpfCoeff(reqRate);
          hpfResetNeeded = true;
          Serial.printf("[I2S] Clock reconfigured to %" PRIu32 " Hz\n",
                        reqRate);
        } else {
          Serial.printf("[I2S] ERROR: Failed to set %" PRIu32 " Hz\n", reqRate);
        }
        i2s_channel_enable(tx_chan);
        if (audioStream != nullptr) {
          xStreamBufferReset(audioStream);
        }
        displayDirty = true;
      }
      pendingSampleRate = 0;
    }

    size_t received = xStreamBufferReceive(audioStream, inputBuf,
                                           sizeof(inputBuf), pdMS_TO_TICKS(5));
    size_t bytesWritten = 0;

    if (received >= 4) {
      size_t aligned = received & ~((size_t)3);
      i2s_channel_write(tx_chan, inputBuf, aligned, &bytesWritten,
                        pdMS_TO_TICKS(10));
    } else {
      // Output silence to keep DMA fed cleanly and avoid pops
      memset(inputBuf, 0, I2S_DMA_FRAME_NUM * 4);
      i2s_channel_write(tx_chan, inputBuf, I2S_DMA_FRAME_NUM * 4, &bytesWritten,
                        pdMS_TO_TICKS(5));
    }
  }
}

// =====================================================================
//  DISPLAY TASK (pinned to Core 0 - low priority)
// =====================================================================
#if ENABLE_OLED
void displayTask(void *param) {
  (void)param;
  int holdL = 0;
  int holdR = 0;

  for (;;) {
    bool connected = usbConnected || (millis() - lastAudioRxTime < 500);

    if (displayDirty && oledReady) {
      displayDirty = false;

      display.clearDisplay();
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);

      // --- Line 1 (y=0): Format + routing/HPF badges ---
      display.setCursor(0, 0);
      if (connected) {
        display.printf("%" PRIu32 "k/%ub %uch", activeSampleRate / 1000,
                       activeBitDepth, activeChannels);
        display.setCursor(82, 0);
        display.print(routingShortName(routingMode));
        if (hpfEnabled) {
          display.setCursor(102, 0);
          display.print("HPF");
        }
      } else {
        display.print("USB Audio Bridge");
      }

      // --- Line 2 (y=10): Volume + status / CLIP ---
      display.setCursor(0, 10);
      display.printf("V:%d%%", lastVol);
      if (muted) {
        display.setCursor(48, 10);
        display.print("[MUTED]");
      } else if (connected && millis() < clipHoldUntil) {
        display.setCursor(96, 10);
        display.print("CLIP!");
      } else if (connected) {
        display.setCursor(48, 10);
        display.print(routingFullName(routingMode));
      }

      // --- Line 3 (y=21..31): Dual L/R VU bars + peak hold ---
      if (connected) {
        const int barX = 8;
        const int barW = 86;
        const int barH = 4;

        int16_t curL = peakL;
        int16_t curR = peakR;
        int wL = map(curL, 0, 32767, 0, barW - 2);
        int wR = map(curR, 0, 32767, 0, barW - 2);
        if (wL > barW - 2)
          wL = barW - 2;
        if (wR > barW - 2)
          wR = barW - 2;

        // Peak-hold ticks (slower decay than filled bar)
        if (wL >= holdL) {
          holdL = wL;
        } else if (holdL > 0) {
          holdL--;
        }
        if (wR >= holdR) {
          holdR = wR;
        } else if (holdR > 0) {
          holdR--;
        }

        // L channel bar
        display.setCursor(0, 19);
        display.print("L");
        display.drawRect(barX, 21, barW, barH, SSD1306_WHITE);
        if (wL > 0) {
          display.fillRect(barX + 1, 22, wL, barH - 2, SSD1306_WHITE);
        }
        if (holdL > 0) {
          display.drawFastVLine(barX + 1 + holdL, 21, barH, SSD1306_WHITE);
        }

        // R channel bar
        display.setCursor(0, 25);
        display.print("R");
        display.drawRect(barX, 27, barW, barH, SSD1306_WHITE);
        if (wR > 0) {
          display.fillRect(barX + 1, 28, wR, barH - 2, SSD1306_WHITE);
        }
        if (holdR > 0) {
          display.drawFastVLine(barX + 1 + holdR, 27, barH, SSD1306_WHITE);
        }

        display.setCursor(100, 23);
        display.print("LIVE");

        // Fast-attack, smooth-release decay
        peakL = (int16_t)(curL * 0.85f);
        peakR = (int16_t)(curR * 0.85f);
      } else {
        holdL = 0;
        holdR = 0;
        display.setCursor(0, 22);
        display.print("Waiting for USB...");
      }

      display.display();
    }

    if (connected) {
      displayDirty = true;
    }
    vTaskDelay(pdMS_TO_TICKS(connected ? 33 : 100));
  }
}
#endif

// =====================================================================
//  I2S SETUP (low-level ESP-IDF driver for precise DMA control)
// =====================================================================

void setupI2S() {
  i2s_chan_config_t chan_cfg =
      I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = I2S_DMA_DESC_NUM;
  chan_cfg.dma_frame_num = I2S_DMA_FRAME_NUM;
  chan_cfg.auto_clear_after_cb = true;

  if (i2s_new_channel(&chan_cfg, &tx_chan, NULL) != ESP_OK) {
    Serial.println("ERROR: Failed to allocate I2S channel!");
    return;
  }

  i2s_std_config_t std_cfg;
  std_cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(DEFAULT_I2S_SAMPLE_RATE);

  std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
      I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);

  // CRITICAL: PCM5102 PLL requires BCLK = 64 x Fs.
  // Setting 32-bit slot width forces BCLK = 64 x Fs while keeping 16-bit data.
  std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
  std_cfg.slot_cfg.ws_width = 32;

  std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  std_cfg.gpio_cfg.bclk = (gpio_num_t)I2S_BCLK;
  std_cfg.gpio_cfg.ws = (gpio_num_t)I2S_LRC;
  std_cfg.gpio_cfg.dout = (gpio_num_t)I2S_DOUT;
  std_cfg.gpio_cfg.din = I2S_GPIO_UNUSED;
  std_cfg.gpio_cfg.invert_flags.mclk_inv = false;
  std_cfg.gpio_cfg.invert_flags.bclk_inv = false;
  std_cfg.gpio_cfg.invert_flags.ws_inv = false;

  if (i2s_channel_init_std_mode(tx_chan, &std_cfg) != ESP_OK) {
    Serial.println("ERROR: Failed to init I2S STD mode!");
    return;
  }
  if (i2s_channel_enable(tx_chan) != ESP_OK) {
    Serial.println("ERROR: Failed to enable I2S channel!");
    return;
  }

  currentI2sSampleRate = DEFAULT_I2S_SAMPLE_RATE;
  updateHpfCoeff(DEFAULT_I2S_SAMPLE_RATE);
  Serial.printf("I2S initialized: %dHz, 16-bit stereo (32-bit slot), DMA=%dx%d\n",
                DEFAULT_I2S_SAMPLE_RATE, I2S_DMA_DESC_NUM, I2S_DMA_FRAME_NUM);
}

// =====================================================================
//  USB HOST AUDIO SETUP
// =====================================================================

void setupUSBAudio() {
  usb = new USB_STREAM();

  // Register state callback BEFORE start()
  usb->registerState(onUsbStateChange, NULL);

  // Wildcards auto-negotiate any UAC1 Alt-1 microphone or audio interface
  usb->uacConfiguration(USB_PREF_CHANNELS, USB_PREF_BIT_DEPTH,
                        USB_PREF_SAMPLE_RATE, USB_MIC_BUF_SIZE, 0, 0, 0, 0);

  usb->uacMicRegisterCb(micCallback, NULL);

  usb->start();
  Serial.println("USB Host started. Waiting for UAC1 audio device...");
}

// =====================================================================
//  DEVICE COMPATIBILITY REPORT PRINTER (runs safely in loop())
// =====================================================================

static void printDeviceReport() {
  size_t count = uacFormatCount;
  size_t activeIdx = uacActiveFormatIdx;

  Serial.println("\n```text");
  Serial.println("[USB DEVICE REPORT]");
  Serial.printf("Active Format : %" PRIu32 " Hz | %u-bit | %u ch\n",
                activeSampleRate, activeBitDepth, activeChannels);
  Serial.printf("I2S Clock     : %" PRIu32 " Hz\n", currentI2sSampleRate);
  if (count == 0) {
    Serial.println("Format List   : (unavailable)");
  } else {
    Serial.printf("Format List   : (%u entries)\n", (unsigned)count);
    for (size_t i = 0; i < count; i++) {
      const uac_frame_size_t &f = uacFormatCache[i];
      if (f.samples_frequence == 0 && f.samples_frequence_max > 0) {
        Serial.printf("  %s [%u] %u ch | %u-bit | %" PRIu32 "-%" PRIu32 " Hz\n",
                      (i == activeIdx) ? "*" : " ", (unsigned)i, f.ch_num,
                      f.bit_resolution, f.samples_frequence_min,
                      f.samples_frequence_max);
      } else {
        Serial.printf("  %s [%u] %u ch | %u-bit | %" PRIu32 " Hz\n",
                      (i == activeIdx) ? "*" : " ", (unsigned)i, f.ch_num,
                      f.bit_resolution, f.samples_frequence);
      }
    }
  }
  Serial.println("```\n");
}

// =====================================================================
//  SETUP
// =====================================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ESP32-S3 Universal UAC1 USB Audio Bridge v2.0 ===");
  Serial.printf("OLED: %s | Controls: %s | Latency target: ~3.5ms\n",
                ENABLE_OLED ? "ON" : "OFF", ENABLE_CONTROLS ? "ON" : "OFF");

#if ENABLE_CONTROLS
  pinMode(BTN_MUTE, INPUT_PULLUP);
  pinMode(BTN_AUX, INPUT_PULLUP);
  analogReadResolution(12);
#endif

#if ENABLE_OLED
  Wire.begin(I2C_SDA, I2C_SCL);
  if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    oledReady = true;
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.print("USB Audio Bridge");
    display.setCursor(0, 12);
    display.print("Initializing...");
    display.display();
  } else {
    Serial.println("WARNING: OLED init failed! Running headless.");
  }
#endif

  // StreamBuffer for lock-free USB -> I2S audio transfer
  audioStream = xStreamBufferCreate(STREAM_BUF_SIZE, STREAM_TRIGGER);
  if (!audioStream) {
    Serial.println("FATAL: Failed to create StreamBuffer!");
  }

  // I2S DAC output
  setupI2S();

  // I2S Output Task (Core 1, highest priority)
  xTaskCreatePinnedToCore(i2sOutputTask, "I2S_Out", 4096, NULL,
                          configMAX_PRIORITIES - 1, NULL, 1);

#if ENABLE_OLED
  // Display Task (Core 0, low priority)
  xTaskCreatePinnedToCore(displayTask, "Display", 4096, NULL, 1, NULL, 0);
#endif

  // USB Host Audio (starts last)
  setupUSBAudio();

  Serial.println("Ready. Plug in any UAC1 USB-C mic, receiver, or interface.");
}

// =====================================================================
//  LOOP (Controls & Serial Reporting only - NO audio processing here)
// =====================================================================

void loop() {
  if (dumpDeviceReport) {
    dumpDeviceReport = false;
    printDeviceReport();
  }

#if ENABLE_CONTROLS
  // --- Volume Pot (EMA-filtered) ---
  int rawVol = analogRead(POT_VOL);
  if (!volInitialized) {
    smoothedVol = rawVol;
    volInitialized = true;
  }
  smoothedVol += 0.05f * (rawVol - smoothedVol);
  int mappedVol = map((int)smoothedVol, 0, 4095, 0, 100);
  if (abs(mappedVol - lastVol) > 3) {
    lastVol = mappedVol;
    currentGain = mappedVol / 100.0f;
    displayDirty = true;
  }

  // --- Mute Button (GPIO 4, debounced) ---
  static bool lastMuteState = false;
  static unsigned long lastMutePress = 0;
  bool mutePressed = (digitalRead(BTN_MUTE) == LOW);
  if (mutePressed && !lastMuteState && (millis() - lastMutePress > 250)) {
    muted = !muted;
    lastMutePress = millis();
    displayDirty = true;
    Serial.printf("Mute: %s\n", muted ? "ON" : "OFF");

    if (!muted && audioStream) {
      xStreamBufferReset(audioStream);
    }
  }
  lastMuteState = mutePressed;

  // --- Mode / HPF Button (GPIO 5: short=<600ms route, long>=600ms HPF) ---
  static bool lastAuxState = false;
  static unsigned long auxPressStart = 0;
  static unsigned long lastAuxRelease = 0;
  static bool auxLongHandled = false;
  bool auxPressed = (digitalRead(BTN_AUX) == LOW);

  if (auxPressed && !lastAuxState && (millis() - lastAuxRelease > 50)) {
    auxPressStart = millis();
    auxLongHandled = false;
  } else if (auxPressed && lastAuxState && !auxLongHandled &&
             (millis() - auxPressStart >= 600)) {
    hpfEnabled = !hpfEnabled;
    hpfResetNeeded = true;
    auxLongHandled = true;
    displayDirty = true;
    Serial.printf("HPF (%.0f Hz): %s\n", HPF_CUTOFF_HZ,
                  hpfEnabled ? "ON" : "OFF");
  } else if (!auxPressed && lastAuxState) {
    lastAuxRelease = millis();
    if (!auxLongHandled && (millis() - auxPressStart >= 40)) {
      RoutingMode nextMode =
          (RoutingMode)(((uint8_t)routingMode + 1) % ROUTE_COUNT);
      routingMode = nextMode;
      displayDirty = true;
      Serial.printf("Routing: %s\n", routingFullName(nextMode));
    }
  }
  lastAuxState = auxPressed;
#endif

  // --- Periodic Serial Status ---
  static unsigned long lastStatusPrint = 0;
  if (millis() - lastStatusPrint > 5000) {
    lastStatusPrint = millis();
    bool connected = usbConnected || (millis() - lastAudioRxTime < 500);
    Serial.printf(
        "[STATUS] %s | %" PRIu32 "Hz/%ub/%uch | Route:%s | HPF:%s | Vol:%d%% | "
        "Mute:%s | Peak L:%d R:%d\n",
        connected ? "CONNECTED" : "WAITING", activeSampleRate, activeBitDepth,
        activeChannels, routingShortName(routingMode),
        hpfEnabled ? "ON" : "OFF", lastVol, muted ? "YES" : "NO", peakL, peakR);
  }

  delay(10);
}

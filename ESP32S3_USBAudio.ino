/**
 * ESP32-S3 USB Audio Receiver (Hollyland Mic → Analog Audio Out)
 *
 * Receives UAC1 audio from a Hollyland wireless microphone USB-C receiver
 * via USB Host, applies digital volume control, and outputs analog audio
 * through a PCM5102 I2S DAC.
 *
 * Required Libraries (Arduino Library Manager):
 * - ESP32_USB_STREAM (by Espressif)
 * - Adafruit GFX Library
 * - Adafruit SSD1306
 *
 * IMPORTANT FOR ARDUINO IDE TOOLS MENU:
 * -> Board:            "ESP32S3 Dev Module"
 * -> USB Mode:         "Hardware CDC and JTAG" (CRITICAL: do NOT use TinyUSB)
 * -> PSRAM:            "Disabled"
 * -> Flash Mode:       "QIO 80MHz"
 * -> Partition Scheme: "Default 4MB" or "Huge APP (3MB No OTA)"
 * -> Core Debug Level: "None"
 *
 * Hardware Map:
 * [I2S PCM5102 DAC]
 * BCLK -> GPIO 16
 * LRC  -> GPIO 17
 * DOUT -> GPIO 18
 *
 * [I2C OLED 128x32]
 * SDA -> GPIO 8
 * SCL -> GPIO 9
 *
 * [Controls]
 * MUTE BTN  -> GPIO 4  (Pull-up to GND)
 * (unused)  -> GPIO 5  (Pull-up to GND)
 * VOLUME    -> GPIO 7  (ADC1_CH6)
 *
 * [USB OTG Host (to Hollyland USB-C receiver)]
 * D- -> GPIO 19
 * D+ -> GPIO 20
 *
 * Latency Budget (optimized):
 *   USB frame:    1.0ms  (USB Full-Speed, unavoidable)
 *   StreamBuffer: 0.1ms  (minimal software overhead)
 *   I2S DMA:      2.0ms  (3x48 frames triple-buffer)
 *   PCM5102:      0.4ms  (internal oversampling filter)
 *   ---------------------------------
 *   ESP32 total: ~3.5ms
 */

#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Wire.h>

// ESP32_USB_STREAM: Arduino wrapper for USB Host UAC1
#include "USB_STREAM.h"

// ESP-IDF low-level I2S driver for precise DMA buffer control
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
//  AUDIO CONFIGURATION
// =====================================================================

// Hollyland USB-C receivers output UAC1 audio.
// Most models: 48kHz, 16-bit, mono.
// Change MIC_CHANNELS to 2 if your Hollyland model outputs stereo.
#define SAMPLE_RATE 48000
#define BIT_DEPTH 16
#define MIC_CHANNELS 1 // 1 = mono (most Hollyland), 2 = stereo

// Bytes per USB frame (1ms at Full-Speed):
//   Mono:   48 samples x 2 bytes = 96 bytes/ms
//   Stereo: 48 samples x 4 bytes = 192 bytes/ms
#define BYTES_PER_MS (SAMPLE_RATE / 1000 * (BIT_DEPTH / 8) * MIC_CHANNELS)

// =====================================================================
//  LOW-LATENCY BUFFER CONFIGURATION
// =====================================================================

// USB mic internal ring buffer (inside USB_STREAM library)
// Must be larger than the mic's minimum required buffer (4608 bytes for Hollyland)
// 100ms = 9600 bytes
#define USB_MIC_BUF_SIZE (BYTES_PER_MS * 100)

// FreeRTOS StreamBuffer between USB callback and I2S output task.
// 20ms capacity: 1ms of 48kHz Stereo = 192 bytes. 20ms = 3840 bytes.
#define STREAM_BUF_SIZE (192 * 20)
#define STREAM_TRIGGER (192) // Wake I2S task after 1ms of data

// I2S DMA: 3 descriptors x 48 frames = 3ms total, ~1ms per buffer.
// Triple-buffering: while DMA sends buffer A, CPU fills B, C is standby.
// This is the practical minimum for glitch-free operation on ESP32-S3.
#define I2S_DMA_DESC_NUM 3
#define I2S_DMA_FRAME_NUM 48 // 48 stereo frames = 1ms at 48kHz

// =====================================================================
//  GLOBALS
// =====================================================================

Adafruit_SSD1306 display(128, 32, &Wire, -1);
USB_STREAM *usb = nullptr;
i2s_chan_handle_t tx_chan = nullptr;
StreamBufferHandle_t audioStream = nullptr;

bool oledReady = false;
bool muted = false;
float currentGain = 0.5f;
int lastVol = -1;
bool displayDirty = true;

// Connection detection: if audio data arrived recently, device is connected.
volatile unsigned long lastAudioRxTime = 0;

// Peak level tracking for VU meter (updated in callback, read in display)
volatile int16_t peakLevel = 0;

// Volume pot EMA filter state
float smoothedVol = 0.0f;
bool volInitialized = false;

// =====================================================================
//  USB AUDIO CALLBACK (runs in USB Host task context - MUST NOT BLOCK)
// =====================================================================

/**
 * Called by the USB_STREAM driver each time a chunk of PCM audio data
 * arrives from the Hollyland mic receiver. Typical: every 1ms (one USB
 * frame), ~96 bytes of mono 48kHz/16-bit PCM.
 *
 * We apply volume scaling in-place here (cheap multiply) and push the
 * data into the StreamBuffer for the I2S output task. Zero-copy where
 * possible; the StreamBuffer avoids the overhead of a FreeRTOS queue.
 */
static void micCallback(mic_frame_t *frame, void *user_arg) {
  if (frame == NULL || frame->data_bytes == 0)
    return;

  lastAudioRxTime = millis();

  // Print format info once so we know what the mic negotiated
  static bool formatPrinted = false;
  if (!formatPrinted) {
    Serial.printf("\n[AUDIO FORMAT] %" PRIu32 " Hz | %" PRIu32 "-bit | Assumed 2 Channels\n", 
                  frame->samples_frequence, frame->bit_resolution);
    formatPrinted = true;
  }

  uint32_t ch = 2; // Hollyland receivers enumerate as Stereo (2 channels)
  uint32_t bits = frame->bit_resolution;
  
  // Buffer to hold our normalized 16-bit Stereo output
  // 20ms of 48kHz stereo = 1920 samples.
  // Static to prevent stack overflow in the USB Host task.
  static int16_t outSamples[1920]; 
  int outIndex = 0;

  if (bits == 16) {
    int16_t *in = (int16_t *)frame->data;
    int numFrames = frame->data_bytes / (2 * ch);
    for (int i = 0; i < numFrames && outIndex < 1918; i++) {
      int16_t L = in[i * ch];
      int16_t R = (ch == 2) ? in[i * ch + 1] : L;
      outSamples[outIndex++] = L;
      outSamples[outIndex++] = R;
    }
  } else if (bits == 24) {
    uint8_t *in = (uint8_t *)frame->data;
    int numFrames = frame->data_bytes / (3 * ch);
    for (int i = 0; i < numFrames && outIndex < 1918; i++) {
      // 24-bit Little Endian: Byte 0 (LSB), Byte 1 (Mid), Byte 2 (MSB)
      // We convert to 16-bit by taking the top 16 bits (Mid and MSB)
      int16_t L = (int16_t)((in[i * ch * 3 + 1]) | (in[i * ch * 3 + 2] << 8));
      int16_t R = L;
      if (ch == 2) {
        R = (int16_t)((in[i * ch * 3 + 3 + 1]) | (in[i * ch * 3 + 3 + 2] << 8));
      }
      outSamples[outIndex++] = L;
      outSamples[outIndex++] = R;
    }
  } else {
    // Unsupported bit depth, drop it
    return;
  }

  // Track peak level for VU meter
  int16_t localPeak = 0;
  for (int i = 0; i < outIndex; i++) {
    int16_t absVal = (outSamples[i] < 0) ? -outSamples[i] : outSamples[i];
    if (absVal > localPeak) localPeak = absVal;
  }
  if (localPeak > peakLevel) peakLevel = localPeak;

  // Apply volume gain (or skip entirely if muted)
  if (muted) return;

  float gain = currentGain;
  for (int i = 0; i < outIndex; i++) {
    int32_t scaled = (int32_t)(outSamples[i] * gain);
    if (scaled > 32767) scaled = 32767;
    if (scaled < -32768) scaled = -32768;
    outSamples[i] = (int16_t)scaled;
  }

  // Push the normalized 16-bit Stereo data to the I2S task
  size_t bytesToSend = outIndex * sizeof(int16_t);
  xStreamBufferSend(audioStream, outSamples, bytesToSend, 0);
}

// =====================================================================
//  I2S OUTPUT TASK (pinned to Core 1 - highest priority)
// =====================================================================

/**
 * Reads audio from the StreamBuffer, converts mono->stereo if needed,
 * and writes to the I2S DMA for the PCM5102 DAC.
 *
 * When no data is available (device disconnected or muted), writes
 * silence to keep the I2S DMA fed and prevent clicks/pops.
 */
void i2sOutputTask(void *param) {
  // Input buffer: holds up to 5ms of normalized 16-bit stereo audio
  const int INPUT_BUF_SIZE = 192 * 5; // 960 bytes
  uint8_t inputBuf[INPUT_BUF_SIZE];

  for (;;) {
    // Wait for audio data with a short timeout.
    size_t received = xStreamBufferReceive(audioStream, inputBuf,
                                            sizeof(inputBuf), pdMS_TO_TICKS(5));

    size_t bytesWritten = 0;

    if (received > 0) {
      // Data is already 16-bit Stereo from the callback - write directly to I2S
      i2s_channel_write(tx_chan, inputBuf, received, &bytesWritten, pdMS_TO_TICKS(10));
    } else {
      // No data: output silence (1ms worth) to keep DMA fed cleanly.
      // This prevents clicks/pops on disconnect/reconnect.
      memset(inputBuf, 0, I2S_DMA_FRAME_NUM * 4);
      i2s_channel_write(tx_chan, inputBuf, I2S_DMA_FRAME_NUM * 4,
                         &bytesWritten, pdMS_TO_TICKS(5));
    }
  }
}

// =====================================================================
//  DISPLAY TASK (pinned to Core 0 - low priority)
// =====================================================================

void displayTask(void *param) {
  for (;;) {
    if (displayDirty && oledReady) {
      displayDirty = false;

      bool connected = (millis() - lastAudioRxTime < 500);

      display.clearDisplay();
      display.setTextSize(1);

      // --- Line 1: Title ---
      display.setCursor(0, 0);
      display.print("USB Audio Receiver");

      // --- Line 2: Volume + Format ---
      display.setCursor(0, 12);
      if (muted) {
        display.printf("V:%d%%  [MUTED]", lastVol);
      } else {
        display.printf("V:%d%%  %dkHz/%db", lastVol, SAMPLE_RATE / 1000,
                       BIT_DEPTH);
      }

      // --- Line 3: VU Meter + Connection ---
      display.setCursor(0, 24);
      if (connected) {
        // Draw VU meter bar
        int16_t currentPeak = peakLevel;
        int barWidth = map(currentPeak, 0, 32767, 0, 80);
        if (barWidth > 80)
          barWidth = 80;

        // Filled bar + outline
        display.fillRect(0, 25, barWidth, 6, SSD1306_WHITE);
        display.drawRect(0, 25, 80, 6, SSD1306_WHITE);

        // Connection indicator
        display.setCursor(84, 24);
        display.print("LIVE");

        // Decay peak for VU meter effect (fast attack, slow release)
        peakLevel = (int16_t)(currentPeak * 0.85f);
      } else {
        display.print("Waiting for USB...");
      }

      display.display();
    }

    // Refresh at ~30fps when audio flows (for VU meter), slower when idle
    bool connected = (millis() - lastAudioRxTime < 500);
    if (connected) {
      displayDirty = true; // Keep refreshing for VU meter animation
    }
    vTaskDelay(pdMS_TO_TICKS(connected ? 33 : 100));
  }
}

// =====================================================================
//  I2S SETUP (low-level ESP-IDF driver for precise DMA control)
// =====================================================================

void setupI2S() {
  // Channel config: low-latency DMA buffer sizing
  i2s_chan_config_t chan_cfg =
      I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = I2S_DMA_DESC_NUM;   // 3 descriptors (triple-buffer)
  chan_cfg.dma_frame_num = I2S_DMA_FRAME_NUM; // 48 frames = 1ms at 48kHz
  chan_cfg.auto_clear_after_cb = true; // Output silence when DMA buffer drains

  if (i2s_new_channel(&chan_cfg, &tx_chan, NULL) != ESP_OK) {
    Serial.println("ERROR: Failed to allocate I2S channel!");
    return;
  }

  // Standard Philips I2S config for PCM5102
  i2s_std_config_t std_cfg;
  std_cfg.clk_cfg.sample_rate_hz = SAMPLE_RATE;
  std_cfg.clk_cfg.clk_src = I2S_CLK_SRC_DEFAULT;
  std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;

  std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
      I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);

  // CRITICAL: PCM5102 PLL requires BCLK = 64 x Fs.
  // Setting 32-bit slot width forces BCLK = 64 x 48000 = 3.072 MHz.
  // Audio data is still 16-bit; the extra bits are zero-padded by hardware.
  std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
  std_cfg.slot_cfg.ws_width = 32;

  // GPIO mapping
  std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED; // PCM5102 uses internal PLL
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

  Serial.printf("I2S initialized: %dHz, %d-bit, stereo, DMA=%dx%d frames\n",
                SAMPLE_RATE, BIT_DEPTH, I2S_DMA_DESC_NUM, I2S_DMA_FRAME_NUM);
}

// =====================================================================
//  USB HOST AUDIO SETUP
// =====================================================================

void setupUSBAudio() {
  usb = new USB_STREAM();

  // explicitly request 2-channel 16-bit audio, which matches Hollyland's native format.
  usb->uacConfiguration(2,                // Mic channels: 2
                         16,               // Mic bit resolution: 16
                         SAMPLE_RATE,      // Mic sample rate
                         USB_MIC_BUF_SIZE, // Mic ring buffer size
                         0, 0, 0, 0        // Speaker: disabled
  );

  // Register mic data callback
  usb->uacMicRegisterCb(micCallback, NULL);

  // Start USB Host stack (begins polling for device connections)
  usb->start();
  Serial.println("USB Host started. Waiting for Hollyland receiver...");
}

// =====================================================================
//  SETUP
// =====================================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ESP32-S3 USB Audio Receiver ===");
  Serial.printf("Config: %dHz / %d-bit / %s\n", SAMPLE_RATE, BIT_DEPTH,
                MIC_CHANNELS == 1 ? "Mono->Stereo" : "Stereo");
  Serial.printf("Latency target: ~3.5ms (ESP32 only)\n");

  // --- Controls ---
  pinMode(BTN_MUTE, INPUT_PULLUP);
  pinMode(BTN_AUX, INPUT_PULLUP);
  analogReadResolution(12);

  // --- OLED ---
  Wire.begin(I2C_SDA, I2C_SCL);
  if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    oledReady = true;
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.print("USB Audio Receiver");
    display.setCursor(0, 12);
    display.print("Initializing...");
    display.display();
  } else {
    Serial.println("WARNING: OLED init failed! Running headless.");
  }

  // --- StreamBuffer (audio pipeline) ---
  audioStream = xStreamBufferCreate(STREAM_BUF_SIZE, STREAM_TRIGGER);
  if (!audioStream) {
    Serial.println("FATAL: Failed to create StreamBuffer!");
  }

  // --- I2S DAC Output ---
  setupI2S();

  // --- I2S Output Task (Core 1, highest priority) ---
  // Pinned to Core 1 to avoid contention with USB Host on Core 0.
  xTaskCreatePinnedToCore(i2sOutputTask, "I2S_Out", 4096, NULL,
                          configMAX_PRIORITIES - 1, NULL, 1);

  // --- Display Task (Core 0, low priority) ---
  xTaskCreatePinnedToCore(displayTask, "Display", 4096, NULL, 1, NULL, 0);

  // --- USB Host Audio (starts last - USB enumeration is timing-critical) ---
  setupUSBAudio();

  Serial.println("Ready. Plug in Hollyland USB-C receiver.");
}

// =====================================================================
//  LOOP (Controls only - NO audio processing here)
// =====================================================================

void loop() {
  // --- Volume Pot (EMA-filtered) ---
  int rawVol = analogRead(POT_VOL);
  if (!volInitialized) {
    smoothedVol = rawVol;
    volInitialized = true;
  }
  smoothedVol += 0.05f * (rawVol - smoothedVol); // EMA alpha = 0.05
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

    // When unmuting, flush any stale data in the stream buffer
    if (!muted && audioStream) {
      xStreamBufferReset(audioStream);
    }
  }
  lastMuteState = mutePressed;

  // --- Periodic Serial Status ---
  static unsigned long lastStatusPrint = 0;
  if (millis() - lastStatusPrint > 5000) {
    lastStatusPrint = millis();
    bool connected = (millis() - lastAudioRxTime < 500);
    Serial.printf("[STATUS] %s | Vol: %d%% | Muted: %s | Peak: %d\n",
                  connected ? "CONNECTED" : "WAITING", lastVol,
                  muted ? "YES" : "NO", peakLevel);
  }

  // loop() runs controls only. Keep it fast, no delays beyond yield.
  delay(10);
}

# 🎙️ ESP32-S3 Universal UAC1 USB Audio Bridge

Turn a **phone-only USB-C wireless microphone** (or almost any class-compliant UAC1 USB mic, headset, synth, or audio interface) into a **plug-and-play analog audio output** — no PC, no phone, and **~3.5 ms** of ESP32 processing latency.

![Version](https://img.shields.io/badge/Version-2.0-informational)
![Status](https://img.shields.io/badge/Status-Stable-brightgreen)
![Platform](https://img.shields.io/badge/Platform-ESP32--S3-blue)
![Framework](https://img.shields.io/badge/Framework-Arduino%20%7C%20PlatformIO-00979C)
![License](https://img.shields.io/badge/License-MIT-purple)

---

## 🎯 Why Build This?

Many modern wireless lavalier kits (like the Hollyland Lark USB-C receivers) only expose digital USB-C audio meant for smartphones. With an ESP32-S3 and a $3 PCM5102 DAC, you can bridge them directly into:

- **DSLR / Mirrorless Cameras** — feed wireless mic audio straight into the 3.5 mm mic input.
- **Mixers, PA Systems & Audio Recorders** — turn USB-C mics or pocket synths into balanced/line-level analog sources.
- **Direct Headphone Monitoring** — ultra-low-latency monitoring with hardware volume, mute, mono/stereo routing, and an 80 Hz rumble filter.
- **Embedded DSP Effects Box** — plug in a UAC1 guitar cable, webcam mic, or USB soundcard dongle and process audio in real time.

---

## ✨ Features (v2.0)

- **Universal UAC1 Auto-Detect:** Uses `UAC_CH_ANY` / `UAC_BITS_ANY` / `UAC_FREQUENCY_ANY` to auto-negotiate **mono or stereo**, **8 / 16 / 24-bit** PCM streams without editing code.
- **Dynamic I2S Sample Rate Switching:** Automatically reconfigures the ESP32-S3 I2S clock to match the connected device (e.g., 16, 32, 44.1, or 48 kHz) — no pitch shift or glitches.
- **Live Channel Routing (`GPIO 5` short press):** Cycle between `Stereo`, `DualMono` (L+R summed to both), `Left→LR`, and `Right→LR` — ideal for dual-mic receivers that put Mic 1 on L and Mic 2 on R.
- **80 Hz High-Pass Filter (`GPIO 5` long press):** 1st-order IIR rumble filter to cut wind and handling noise.
- **Soft Limiter + Clip Indicator:** Prevents harsh digital clipping on loud transients above ~-0.9 dBFS and flashes `CLIP!` on the OLED.
- **Dual L/R Stereo VU Meter:** Real-time 30 fps OLED display showing the actual negotiated format (`48k/24b 2ch`), routing mode, HPF badge, volume, peak-hold ticks, and live L/R bars.
- **Minimal Hardware Flags:** Build headless or control-free with `#define ENABLE_OLED 0` / `#define ENABLE_CONTROLS 0`.
- **Self-Reporting Diagnostics:** Prints a paste-ready `[USB DEVICE REPORT]` block on Serial Monitor whenever a device connects to simplify compatibility testing.
- **Pop-Free Disconnects:** Continuously feeds silence to the I2S DMA when muted or unplugged.

---

## 📡 Signal Flow

```mermaid
flowchart LR
    Src[USB-C Mic / Rx / Interface] -->|USB UAC1| ESP[ESP32-S3 Host]
    Pot[10k Pot / Buttons] -->|Vol / Mute / Route / HPF| ESP
    ESP -->|I2S Auto-Rate| DAC[PCM5102 DAC]
    ESP -->|I2C 0x3C| OLED[128x32 OLED]
    DAC -->|3.5mm Analog| Out[Camera / Mixer / Headphones]
```

---

## 🛠️ Hardware Requirements & Wiring

- **ESP32-S3 Development Board** (must expose native USB `D-` GPIO 19 / `D+` GPIO 20)
- **PCM5102 I2S Audio DAC**
- **USB-C Female to USB-A Male OTG adapter** *(for plugging the mic/receiver into the ESP32)*
- *(Optional)* **128×32 I2C OLED Display** (`SSD1306`, address `0x3C`)
- *(Optional)* **10k Potentiometer** (volume) + **2× Push Buttons** (Mute, Mode/HPF)

![Wiring Diagram](docs/wiring.svg)

| Component | Pin Function | ESP32-S3 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **PCM5102 (DAC)** | BCLK | GPIO 16 | |
| | LRC (WS) | GPIO 17 | |
| | DOUT | GPIO 18 | |
| | VIN / GND | 5V or 3.3V / GND | **CRITICAL:** Wire PCM5102 `SCK` → `GND` for internal PLL |
| **OLED (I2C)** | SDA | GPIO 8 | Optional (`ENABLE_OLED 1`) |
| | SCL | GPIO 9 | Address `0x3C` |
| | VCC / GND | 3.3V / GND | |
| **USB Host** | D- | GPIO 19 | USB Data Minus |
| | D+ | GPIO 20 | USB Data Plus |
| | VBUS | 5V | Powers the attached USB audio device |
| **Controls** | MUTE | GPIO 4 | Momentary button to GND (internal pull-up) |
| | MODE / HPF | GPIO 5 | Short press: cycle routing · Long press (≥600 ms): toggle 80 Hz HPF |
| | VOLUME POT | GPIO 7 | Center wiper to GPIO 7 (`ADC1_CH6`), outers to 3.3V / GND |

### Minimal Hardware Mode
Want to test with just an **ESP32-S3 + PCM5102**? Edit the top of [ESP32S3_USBAudio.ino](ESP32S3_USBAudio.ino):

```cpp
#define ENABLE_OLED 0          // No OLED libraries required
#define ENABLE_CONTROLS 0      // Skip pot/buttons
#define DEFAULT_VOLUME_PCT 100 // Fixed output gain
```

---

## 🎛️ Controls

| Control | Action |
| :--- | :--- |
| **Potentiometer (`GPIO 7`)** | Smooth EMA-filtered volume (`0–100%`) |
| **Mute Button (`GPIO 4`)** | Toggle mute on/off (flushes stale buffer on unmute) |
| **Aux Button (`GPIO 5`) — Short Press** | Cycle routing: `Stereo` → `DualMono` → `Left→LR` → `Right→LR` |
| **Aux Button (`GPIO 5`) — Long Press (≥ 600 ms)** | Toggle 80 Hz High-Pass Filter (`HPF`) |

---

## 🔌 Device Compatibility Matrix & UAC1 Limits

Because of the ESP32-S3 Full-Speed USB-OTG peripheral and Espressif's `ESP32_USB_STREAM` library:

- ✅ **Supported:** Class-compliant **UAC1** devices (`bcdADC == 0x0100`), PCM formats (`8 / 16 / 24-bit`, mono or stereo, up to `48 kHz`), exposed on **Alternate Setting 1**.
- ⚠️ **Power Limit:** Bus-powered +48V phantom-power audio interfaces may brown out the ESP32's 5V rail. Use a **powered USB hub** for high-draw devices.
- ❌ **Not Supported:** **UAC2-only** pro audio interfaces (unless they offer a hardware UAC1/compatibility switch) or devices that only expose usable audio on `bAlternateSetting > 1`.

| Device / Category | Expected Format | Status | Notes |
| :--- | :--- | :--- | :--- |
| **Hollyland Lark USB-C Receiver** | 48 kHz / 24-bit / 2 ch | ✅ Verified | Tested hardware-in-loop |
| DJI Mic / Mic 2, Røde Wireless GO II / ME, Boya, Saramonic | 48 kHz / 16–24-bit / 1–2 ch | 🟡 Expected (UAC1) | Use `L>` / `R>` / `DualMono` for split-track receivers |
| USB Desktop & Lav Mics (Fifine, Samson, AT2020USB, webcams) | 16–48 kHz / 16-bit / 1 ch | 🟡 Expected (UAC1) | Auto-duplicated to stereo |
| UAC1 Audio Interfaces & Synths (Behringer UCA202, UM2, guitar cables, $3 USB dongles) | 44.1–48 kHz / 16-bit / 1–2 ch | 🟡 Expected (UAC1) | Dynamic I2S clock matches 44.1 kHz |
| UAC2-only Interfaces (e.g. Focusrite Scarlett 4th Gen, Røde NT-USB+) | UAC2 | ❌ Unsupported | Rejected by `ESP32_USB_STREAM` (`bcdADC != 0x0100`) |

> **Tested a device?** Plug it in, copy the `[USB DEVICE REPORT]` block printed on Serial Monitor (`115200` baud), and open a **[USB Device Compatibility Report](.github/ISSUE_TEMPLATE/device_report.md)** issue!

---

## 💻 Software Setup

### Option A: Arduino IDE
Install these libraries via **Arduino Library Manager** (note: `Adafruit GFX` and `Adafruit SSD1306` are only needed when `ENABLE_OLED == 1`):
1. `ESP32_USB_STREAM` (by Espressif)
2. `Adafruit GFX Library`
3. `Adafruit SSD1306`

#### Critical Arduino IDE Settings
| Setting | Value | Why? |
| :--- | :--- | :--- |
| **Board** | `ESP32S3 Dev Module` | |
| **USB Mode** | `Hardware CDC and JTAG` *(or Disabled)* | **CRITICAL:** Do *not* select TinyUSB! TinyUSB runs in Device mode and will crash/boot-loop when the USB Host driver starts. |
| **PSRAM** | `Disabled` | Avoids unnecessary memory overhead and timing issues. |
| **Flash Mode** | `QIO 80MHz` | Standard fast flash configuration for ESP32-S3. |
| **Core Debug Level** | `None` *(or `Verbose` for debugging)* | Use `Verbose` to inspect raw USB descriptors during troubleshooting. |

### Option B: PlatformIO
A ready-to-use [platformio.ini](platformio.ini) targeting `pioarduino` (ESP32 Arduino core 3.x) is included:

```bash
pio run -t upload
pio device monitor
```

---

## ⏱️ Latency Breakdown (at 48 kHz)

| Processing Stage | Latency Contribution |
| :--- | ---: |
| USB Isochronous Polling | ~1.0 ms |
| ESP32 StreamBuffer | ~0.1 ms |
| I2S DMA (Triple-buffered, 3×48 frames) | 2.0 ms |
| PCM5102 Internal Oversampling | 0.4 ms |
| **Total ESP32 Processing** | **~3.5 ms** |
| *Hollyland Wireless Link* | *~17.0 ms* |
| **Total End-to-End** | **~20.5 ms** |

---

## 🐛 Troubleshooting

- **ESP32 boot-loops when a USB mic is plugged in:**
  - Verify **USB Mode** is set to `Hardware CDC and JTAG` (NOT TinyUSB).
  - Power brownout: supply the ESP32 from a solid 5V 2A source or plug the USB device through a powered USB hub.
- **Stuck on `Waiting for USB...`:**
  - Confirm 5V VBUS reaches the USB-C adapter and `D-`/`D+` are wired to GPIO 19/20.
  - Enable `Core Debug Level: Verbose` and check if Serial prints `UAC version 0x0200 Not supported` (device is UAC2-only).
- **Audio is white noise / static:**
  - Confirm the Serial Monitor `[USB DEVICE REPORT]` matches your device's bit depth and channel count (8/16/24-bit, 1/2 ch).
- **Audio is distorted or clipping:**
  - Watch for `CLIP!` on the OLED and lower the device's input gain or turn down the volume potentiometer.
- **No audio output:**
  - Verify the PCM5102 `SCK` pin is permanently connected to `GND`. If left floating, the DAC's internal PLL will not lock and output remains silent.

---

*Built for ultra-low-latency live wireless audio monitoring and universal UAC1 experiments.*

# 🎙️ ESP32-S3 UAC Audio Receiver

Transform your ESP32-S3 into a high-fidelity **USB Audio Class (UAC1) Host**! This firmware allows your ESP32-S3 to receive pristine digital audio directly from USB-C microphones and wireless receivers (such as the **Hollyland Lark** series), apply zero-latency digital volume control, and output analog audio via a PCM5102 I2S DAC.

Built for live audio applications, it dynamically parses 24-bit/16-bit stereo formats and utilizes FreeRTOS StreamBuffers to achieve **< 4ms** of internal processing latency.

![Project Status](https://img.shields.io/badge/Status-Stable-brightgreen)
![Platform](https://img.shields.io/badge/Platform-ESP32--S3-blue)
![Framework](https://img.shields.io/badge/Framework-Arduino-00979C)
![License](https://img.shields.io/badge/License-MIT-purple)

---

## ✨ Features

- **Driverless UAC1 Host**: Connect any class-compliant USB microphone or wireless receiver (tested specifically with Hollyland USB-C receivers).
- **Dynamic Format Parsing**: Automatically detects and decodes 16-bit and 24-bit audio streams on the fly to prevent byte-misalignment (white noise).
- **Ultra-Low Latency**: ~3.5ms internal audio pipeline latency (perfect for live video/audio applications).
- **Hardware Volume Control**: Real-time volume scaling via a standard 10k potentiometer.
- **OLED Status Display**: Live VU meter, volume percentage, connection status, and active audio format.
- **Pop-Free Disconnects**: Gracefully outputs silence to the I2S DMA when the USB device is unplugged.

## 📡 Signal Flow

```mermaid
flowchart LR
    Mic[Hollyland Mic] -.->|Wireless| Rx[USB-C Receiver]
    Rx -->|USB UAC1| ESP32[ESP32-S3 Host]
    Pot[10k Potentiometer] -->|Volume Control| ESP32
    ESP32 -->|I2S| DAC[PCM5102 DAC]
    ESP32 -->|I2C| OLED[128x32 OLED]
    DAC -->|Analog Out| Speakers[Headphones/Speakers]
```

## 🛠️ Hardware Requirements

*   **ESP32-S3 Development Board** (Must expose USB D+/D- pins 19 and 20)
*   **PCM5102 I2S Audio DAC**
*   **128x32 I2C OLED Display** (SSD1306)
*   **USB-C to USB-A OTG adapter** (To plug the receiver into the ESP32)
*   **1x Push Button** (For Mute functionality)
*   **1x 10k Potentiometer** (For Volume control)

### Wiring Diagram

| Component | Pin Function | ESP32-S3 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **PCM5102 (DAC)** | BCLK | GPIO 16 | |
| | LRC (WS) | GPIO 17 | |
| | DOUT | GPIO 18 | |
| | VIN / GND | 5V/3.3V / GND | **Crucial:** PCM5102 SCK pin must be wired to GND |
| **OLED (I2C)** | SDA | GPIO 8 | |
| | SCL | GPIO 9 | |
| | VCC / GND | 3.3V / GND | |
| **USB Host** | D- | GPIO 19 | USB Data Minus |
| | D+ | GPIO 20 | USB Data Plus |
| | VBUS | 5V | The ESP32 must supply 5V to power the receiver |
| **Controls** | MUTE | GPIO 4 | Button (Connects to GND, internal Pull-Up) |
| | VOLUME POT | GPIO 7 | Center pin to GPIO 7, outers to 3.3V / GND |

---

## 💻 Software Setup

### Required Arduino Libraries
Install the following via the Arduino Library Manager:
1. `ESP32_USB_STREAM` (by Espressif)
2. `Adafruit GFX Library`
3. `Adafruit SSD1306`

### Crucial Arduino IDE Settings
To prevent the Arduino Core from fighting with the USB Host driver, you **must** configure the USB Mode correctly in the `Tools` menu before uploading:

| Setting | Value | Why? |
| :--- | :--- | :--- |
| **Board** | ESP32S3 Dev Module | |
| **USB Mode** | `Hardware CDC and JTAG` *(or Disabled)* | **CRITICAL:** Do *not* select TinyUSB! TinyUSB runs in Device mode and will cause an immediate boot loop/crash when the Host driver starts. |
| **PSRAM** | `Disabled` | Avoids unnecessary memory overhead and timing issues. |
| **Flash Mode** | `QIO 80MHz` | Standard fast flash configuration for ESP32-S3. |
| **Core Debug Level** | `None` *(or `Verbose` for debugging)* | Use `Verbose` if you need to inspect USB descriptor parsing and formats. |

---

## ⏱️ Latency Breakdown

This firmware was designed specifically to minimize audio delay for live monitoring.

| Processing Stage | Latency Contribution |
| :--- | ---: |
| USB Isochronous Polling | ~1.0 ms |
| ESP32 StreamBuffer | ~0.1 ms |
| I2S DMA (Triple-buffered) | 2.0 ms |
| PCM5102 Internal Oversampling | 0.4 ms |
| **Total ESP32 Processing** | **~3.5 ms** |
| *Hollyland Wireless Link* | *~17.0 ms* |
| **Total End-to-End** | **~20.5 ms** |

*(Note: Audio latency below 30ms is generally imperceptible for video/audio synchronization).*

---

## 🐛 Troubleshooting

*   **ESP32 Boot Loops when mic is plugged in:**
    *   *Cause 1:* Your "USB Mode" in Arduino IDE is set to TinyUSB. Change it to `Hardware CDC and JTAG`.
    *   *Cause 2:* Power brownout. The microphone receiver is drawing too much inrush current. Try powering the ESP32 from a stronger 5V 2A source, or plug the mic in through a powered USB hub.
*   **Audio is pure white noise / static:**
    *   This happens if the audio bit-depth is misaligned. The code automatically parses 16-bit and 24-bit formats. Ensure your Serial Monitor prints `[AUDIO FORMAT] 48000 Hz | 24-bit | Assumed 2 Channels` when the mic connects.
*   **Audio is jittering / stuttering violently:**
    *   The FreeRTOS `STREAM_BUF_SIZE` might be too small for the incoming audio format. It is currently sized for 20ms of 16-bit Stereo (3840 bytes), which safely absorbs USB polling jitter.
*   **No audio output:**
    *   Verify the PCM5102 `SCK` pin is permanently grounded. If it floats, the DAC's internal PLL will not generate the master clock, resulting in total silence.

---
*Created with ❤️ for live wireless audio monitoring.*

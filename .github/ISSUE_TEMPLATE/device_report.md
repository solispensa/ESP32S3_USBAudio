---
name: USB Device Compatibility Report
about: Report a tested USB microphone, wireless receiver, or audio interface
title: "[Device Report] <Brand & Model>"
labels: compatibility
assignees: ''
---

## Device Info
- **Device Brand & Model:** 
- **Category:** (Wireless mic receiver / USB mic / USB audio interface / Webcam / Headset / Synth)
- **Result:** (Works cleanly / Works with quirks / Not detected / Audio glitches)
- **USB Hub Used?** (Direct OTG / Powered USB Hub)

## Board & Firmware
- **ESP32-S3 Board:** 
- **Firmware Version / Commit:** (e.g. `v2.0`)
- **Build Environment:** (Arduino IDE / PlatformIO)

## Serial `[USB DEVICE REPORT]` Output
Paste the full `[USB DEVICE REPORT]` block printed on Serial Monitor (`115200` baud) when the device is plugged in:

```text
[USB DEVICE REPORT]
Active Format : ...
I2S Clock     : ...
Format List   : ...
```

## Notes
Any observations about latency, sample rate switching, power draw, distortion, or mono/stereo routing:

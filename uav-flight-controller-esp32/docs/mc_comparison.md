# Microcontroller Comparison — UAV FC Selection

## Summary Recommendation

| Use Case | Recommended MCU |
|---|---|
| Rapid prototyping + WiFi telemetry | XIAO ESP32-S3 |
| Production flight controller | STM32F411 (Black Pill) |
| Paper/academic simulation only | Any (irrelevant) |
| Budget sensor breakout | Blue Pill (non-FC use only) |

## Detailed Comparison

| Feature | Blue Pill F103 | Black Pill F411 | XIAO ESP32-S3 |
|---|---|---|---|
| Core | Cortex-M3 | Cortex-M4F | Xtensa LX7 ×2 |
| Clock | 72 MHz | 168 MHz | 240 MHz |
| FPU | ❌ | ✅ | ✅ |
| Flash | 64–128 KB | 512 KB | 8 MB |
| RAM | 20 KB | 128 KB | 512 KB + 8 MB PSRAM |
| WiFi | ❌ | ❌ | ✅ WiFi 6 |
| Bluetooth | ❌ | ❌ | ✅ BT 5 |
| USB | Buggy | Stable | USB-OTG native |
| UART count | 3 | 6 | 3 hardware |
| DMA | Basic | Full DMA2 | Yes |
| Timers | 4 | 11 | LEDC + hardware |
| ADC | 10-ch 12-bit | 11-ch 12-bit | 10-ch 12-bit |
| Price (INR) | ~130 | ~280 | ~650 |
| ArduPilot target | ❌ insufficient | ✅ supported | ❌ not supported |
| PlatformIO | ✅ | ✅ | ✅ (Arduino fw) |

## Why Not Blue Pill for FC?
- Only 20KB RAM — not enough for MAVLink + PID + sensor buffers simultaneously
- 72MHz — borderline for 500Hz control loop with floating point
- Buggy USB implementation (CH32F103 clone epidemic)
- Limited DMA channels

## Why Black Pill for Production FC?
- STM32F411 is the exact MCU used in many open-source FC designs (F4 Betaflight boards)
- Full hardware FPU for fast float math
- 6 UARTs — enough for GPS + ELRS + telemetry + debug simultaneously
- Mature ArduPilot/Betaflight toolchain support

## Why ESP32-S3 for Prototyping?
- Built-in WiFi = no extra telemetry hardware needed for bench testing
- 8MB flash = plenty for OTA, logging, web server
- Arduino framework = fastest iteration speed
- XIAO form factor = smallest possible footprint

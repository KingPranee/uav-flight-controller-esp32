# UAV Flight Controller — ESP32 / STM32

> Custom embedded flight controller firmware targeting ESP32-S3 and STM32 platforms  
> Developed at SSN College of Engineering | Spartan Aero Club

[![PlatformIO](https://img.shields.io/badge/Built%20with-PlatformIO-orange)](https://platformio.org/)
[![ESP32-S3](https://img.shields.io/badge/Target-ESP32--S3-blue)](https://www.seeedstudio.com/XIAO-ESP32S3-p-5627.html)
[![STM32](https://img.shields.io/badge/Target-STM32F4-green)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![ArduPilot](https://img.shields.io/badge/Compatible-ArduPilot-red)](https://ardupilot.org/)

## Overview

This repository covers embedded flight controller development for UAV platforms, including:

- **Custom ESP32-S3 FC firmware** — lightweight attitude controller for small quads
- **STM32 peripheral drivers** — I2C, SPI, UART, DMA, CAN bus drivers for sensor integration
- **ArduPilot SITL setup** — ArduCopter simulation environment on Ubuntu 22.04
- **Sensor libraries** — MPU6050/MPU9250 IMU, BMP280 barometer, VL53L0X ToF, GPS NMEA
- **MAVLink companion scripts** — Python MAVSDK / pymavlink tools

## Supported Hardware

| Platform | MCU | Notes |
|---|---|---|
| XIAO ESP32-S3 | ESP32-S3 (Xtensa LX7 240MHz) | Primary dev board |
| STM32 Black Pill | STM32F411 (168MHz) | Recommended over Blue Pill |
| STM32 Blue Pill | STM32F103 (72MHz) | Limited flash, avoid for FC |
| TBS Lucid H7 Wing | STM32H743 | Production FC — ArduPlane |
| Cube Orange+ | STM32H753 | Production FC — ArduCopter |

---

## Repository Structure

```
uav-flight-controller-esp32/
├── src/
│   ├── sensors/         # IMU, baro, GPS, ToF drivers
│   ├── control/         # PID attitude/rate controller
│   ├── comms/           # MAVLink, ELRS, I2C, SPI, CAN
│   └── utils/           # Kalman filter, ring buffer, math
├── include/             # Header files
├── platformio/          # PlatformIO project configs
├── schematics/          # Wiring diagrams (SVG/PNG)
├── docs/
│   ├── stm32_peripherals.md
│   ├── esp32s3_pinout.md
│   ├── ardupilot_sitl.md
│   └── mc_comparison.md
└── scripts/
    ├── sitl_setup.sh    # ArduPilot SITL installer
    └── mavlink_test.py  # Basic MAVLink connectivity test
```

---

## Quick Start — ArduPilot SITL

```bash
# Run the SITL setup script (Ubuntu 22.04)
chmod +x scripts/sitl_setup.sh
./scripts/sitl_setup.sh

# Start ArduCopter SITL
cd ardupilot
sim_vehicle.py -v ArduCopter --console --map
```

See [`docs/ardupilot_sitl.md`](docs/ardupilot_sitl.md) for full setup.

---

## Quick Start — ESP32-S3 Firmware

```bash
# Install PlatformIO
pip install platformio

# Build and upload
cd platformio
pio run -e xiao_esp32s3 -t upload

# Monitor serial
pio device monitor -b 115200
```

---

## PID Controller (Core)

The attitude controller is a cascaded P–PID:

```
Desired Angle → [P] → Desired Rate → [PID] → Motor Mix → Motors
```

Tunable gains in `include/pid_config.h`:

```cpp
#define ROLL_P   4.5f
#define ROLL_I   0.02f
#define ROLL_D   0.15f

#define PITCH_P  4.5f
#define PITCH_I  0.02f
#define PITCH_D  0.15f

#define YAW_P    3.0f
#define YAW_I    0.01f
#define YAW_D    0.0f
```

---

## Microcontroller Comparison

| Feature | Blue Pill (F103) | Black Pill (F411) | XIAO ESP32-S3 |
|---|---|---|---|
| Clock | 72 MHz | 168 MHz | 240 MHz |
| Flash | 64/128 KB | 512 KB | 8 MB |
| RAM | 20 KB | 128 KB | 512 KB |
| USB | USB-FS (buggy) | USB-FS (stable) | USB-OTG |
| WiFi/BT | ✗ | ✗ | ✓ WiFi6 + BT5 |
| UART | 3 | 6 | 3 |
| I2C | 2 | 3 | 2 |
| SPI | 2 | 3 | 2 |
| CAN | ✗ | ✗ | TWAI (CAN2.0) |
| Price (INR) | ~130 | ~280 | ~650 |
| **Recommended** | ✗ Avoid | ✓ Good | ✓ Best for prototyping |

---

## License

MIT License — see [LICENSE](LICENSE)

## Acknowledgements

Spartan Aero Club, SSN College of Engineering  
STM32 HAL documentation, ArduPilot community

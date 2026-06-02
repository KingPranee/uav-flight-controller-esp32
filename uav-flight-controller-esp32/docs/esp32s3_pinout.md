# XIAO ESP32-S3 Pinout Reference — UAV FC

## Board Overview

The **Seeed XIAO ESP32-S3** is the primary development board for the UAV flight controller prototype. It combines compact size (21×17.5mm) with powerful specs:

- **MCU:** ESP32-S3 dual-core Xtensa LX7 @ 240MHz
- **RAM:** 512KB SRAM + 8MB PSRAM
- **Flash:** 8MB
- **Wireless:** WiFi 6 (802.11ax) + Bluetooth 5 BLE
- **USB:** USB-OTG (native USB)
- **Current:** 3.3V I/O, 5V tolerant on some pins (check datasheet)

---

## Pinout Diagram (Text)

```
                    ┌──────────────────┐
                    │  XIAO ESP32-S3   │
              5V ───┤ 5V          GND ├─── GND
             GND ───┤ GND         3V3 ├─── 3.3V out
  GPIO43(TX/UART0)──┤ TX           D10├─── GPIO9  (SPI SS / PWM)
  GPIO44(RX/UART0)──┤ RX           D9 ├─── GPIO8  (SPI MISO / PWM)
   GPIO1 (A0/D0) ───┤ D0           D8 ├─── GPIO7  (SPI MOSI / PWM)
   GPIO2 (A1/D1) ───┤ D1           D7 ├─── GPIO44 (RX / UART)
   GPIO3 (A2/D2) ───┤ D2           D6 ├─── GPIO43 (TX / UART)
   GPIO4 (A3/D3) ───┤ D3           D5 ├─── GPIO6  (SCL / I2C)
   GPIO5 (SDA)  ────┤ D4           D4 ├─── GPIO5  (SDA / I2C)
   GPIO6 (SCL)  ────┤ D5          RST ├─── RESET
                    └──────────────────┘
                         [ USB-C ]
```

---

## Pin Assignment for UAV FC

| Pin Label | GPIO | FC Function | Notes |
|---|---|---|---|
| D0 | GPIO1 | SBUS / ELRS RX | UART RX for RC input |
| D1 | GPIO2 | Spare UART TX | Debug or second serial |
| D2 | GPIO3 | Motor 1 PWM | Front-Right ESC |
| D3 | GPIO4 | Motor 2 PWM | Front-Left ESC |
| D4 | GPIO5 | I2C SDA | MPU6050 |
| D5 | GPIO6 | I2C SCL | MPU6050 |
| D6 | GPIO43 | UART0 TX | USB debug / telemetry |
| D7 | GPIO44 | UART0 RX | USB debug |
| D8 | GPIO7 | Motor 3 PWM | Rear-Right ESC |
| D9 | GPIO8 | Motor 4 PWM | Rear-Left ESC |
| D10 | GPIO9 | SPI SS | Spare / SPI flash |
| A0 | GPIO1 | (shared with D0) | |
| A1 | GPIO2 | RSSI analog | RC signal quality |
| A2 | GPIO3 | Battery voltage | Voltage divider sense |
| A3 | GPIO4 | Current sense | Analog current sensor |

---

## ESC PWM Output (LEDC)

ESP32-S3 uses the **LEDC** peripheral (originally for LED control) for PWM. It has 8 high-speed channels.

```
Motor 1 (Front-Right) → GPIO3  → LEDC Channel 0
Motor 2 (Front-Left)  → GPIO4  → LEDC Channel 1
Motor 3 (Rear-Right)  → GPIO7  → LEDC Channel 2
Motor 4 (Rear-Left)   → GPIO8  → LEDC Channel 3
```

**PWM settings for ESCs:**
```cpp
ledcSetup(0, 400, 12);       // Channel 0, 400Hz, 12-bit
ledcAttachPin(GPIO3, 0);
// 1000µs = duty 1638  (1000/2500 × 4095)
// 2000µs = duty 3276  (2000/2500 × 4095)
```

---

## I2C IMU (MPU6050)

```
MPU6050 VCC → 3.3V (use 3.3V — ESP32-S3 is 3.3V I/O!)
MPU6050 GND → GND
MPU6050 SDA → D4 (GPIO5)
MPU6050 SCL → D5 (GPIO6)
MPU6050 AD0 → GND (I2C address 0x68)
MPU6050 INT → D2 (GPIO3) — optional data-ready interrupt

Pull-ups: 4.7kΩ on SDA and SCL to 3.3V (external — required for reliable I2C)
```

> ⚠️ Do NOT connect MPU6050 VCC to 5V when using XIAO ESP32-S3. The board is 3.3V I/O. The GY-521 module has an onboard 3.3V regulator — connect to 3.3V directly (bypass onboard reg) or 5V to the module's VCC (uses onboard reg) — either works. Check your specific module.

---

## UART for ELRS (SBUS/CRSF)

```
ELRS EP2 Nano TX → D0 (GPIO1)  [UART RX]
ELRS EP2 Nano RX → D1 (GPIO2)  [UART TX]
ELRS EP2 Nano 5V → 5V
ELRS EP2 Nano GND → GND

Arduino code:
  Serial1.begin(420000, SERIAL_8N1, 1, 2);  // GPIO1=RX, GPIO2=TX
  // Protocol: CRSF at 420000 baud
```

---

## Power Notes

- **Input:** 5V via USB-C or VIN pin
- **3.3V output:** Max ~700mA from onboard LDO
- **Do NOT** power 4× servo MG996R from XIAO 3.3V — use external 5V/5A BEC
- ESC signal wires (thin) are fine — 3.3V PWM is accepted by all modern BLHeli ESCs
- Battery voltage sensing: Use voltage divider (e.g. 100kΩ + 10kΩ) to scale 25.2V (6S) → 2.3V → ADC safe

---

## Comparison: XIAO ESP32-S3 vs Black Pill vs Blue Pill

| Feature | XIAO ESP32-S3 | Black Pill (F411) | Blue Pill (F103) |
|---|---|---|---|
| Clock | 240 MHz | 168 MHz | 72 MHz |
| WiFi/BT | ✅ WiFi6+BT5 | ❌ | ❌ |
| PWM channels | 8 (LEDC) | 16+ (TIM) | 6 |
| I2C | 2 | 3 | 2 |
| ADC | 10 (12-bit) | 11 (12-bit) | 10 (12-bit) |
| Flash | 8 MB | 512 KB | 64–128 KB |
| Price (INR) | ~650 | ~280 | ~130 |
| USB native | USB-OTG | USB-FS | USB-FS (buggy) |
| For prototyping | ⭐ Best | ✅ Good | ⚠️ Avoid |
| For production FC | ⚠️ (WiFi latency concern) | ⭐ Best | ❌ Insufficient |

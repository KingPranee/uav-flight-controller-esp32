# STM32 Peripherals Reference — UAV FC Development

> Unit V Summary — Embedded Systems (STM32-focused)  
> SSN College of Engineering | EEE Dept

---

## 1. GPIO

| Register | Purpose |
|---|---|
| `GPIOx_MODER` | Pin mode: Input / Output / Alternate Function / Analog |
| `GPIOx_ODR` | Output Data Register |
| `GPIOx_IDR` | Input Data Register |
| `GPIOx_BSRR` | Atomic bit set/reset (preferred over ODR for thread safety) |
| `GPIOx_AFRL/H` | Alternate function selection (AF0–AF15) |

**HAL usage:**
```c
GPIO_InitTypeDef GPIO_InitStruct = {0};
GPIO_InitStruct.Pin  = GPIO_PIN_5;
GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
GPIO_InitStruct.Pull = GPIO_NOPULL;
GPIO_InitStruct.Speed= GPIO_SPEED_FREQ_LOW;
HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
```

---

## 2. Timers & PWM

STM32 timers are used for PWM generation (ESC signals), encoder reading, and timebase.

### PWM (for ESC motor control)

```c
// Configure TIM2 CH1 for 400Hz PWM (50Hz for standard servo: ARR=19999)
// APB1 clock = 84MHz, Prescaler = 84-1, ARR = 2499
// → 84MHz / 84 / 2500 = 400Hz

htim2.Init.Prescaler = 83;
htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
htim2.Init.Period = 2499;
htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;

// CCR for 1000µs (min throttle):
// CCR = (1000µs / 2500µs) × 2500 = 1000
TIM2->CCR1 = 1000;

// CCR for 2000µs (max throttle):
TIM2->CCR1 = 2000;

HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
```

### Encoder Mode (for brushed motor feedback)

```c
// TIM3 in encoder mode — counts A/B quadrature pulses
htim3.Init.Period = 65535;
sConfig.EncoderMode = TIM_ENCODERMODE_TI12;  // Both edges
HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
int32_t count = (int32_t)TIM3->CNT;
```

---

## 3. UART

Used for: GPS (NMEA), ELRS (CRSF), telemetry (MAVLink), debug.

```c
// Init: 115200 8N1
huart1.Init.BaudRate   = 115200;
huart1.Init.WordLength = UART_WORDLENGTH_8B;
huart1.Init.StopBits   = UART_STOPBITS_1;
huart1.Init.Parity     = UART_PARITY_NONE;

// Transmit
uint8_t msg[] = "Hello\r\n";
HAL_UART_Transmit(&huart1, msg, sizeof(msg)-1, HAL_MAX_DELAY);

// Receive with DMA (non-blocking — preferred for FC)
HAL_UART_Receive_DMA(&huart1, rx_buf, RX_BUF_SIZE);
```

**CRSF (ELRS) UART config:** 420000 baud, 8N1 — non-standard baud, requires manual BRR calculation.

---

## 4. SPI

Used for: high-speed IMUs (ICM-42688, BMI088), flash memory, OSD chips.

```c
// Init: SPI1 Master, CPOL=0, CPHA=0, 8-bit, MSB first
hspi1.Init.Mode      = SPI_MODE_MASTER;
hspi1.Init.Direction = SPI_DIRECTION_2LINES;
hspi1.Init.DataSize  = SPI_DATASIZE_8BIT;
hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
hspi1.Init.CLKPhase    = SPI_PHASE_1EDGE;
hspi1.Init.NSS         = SPI_NSS_SOFT;
hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8; // 84/8 = 10.5 MHz

// Read register from ICM-42688
HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);  // CS low
uint8_t tx[2] = {reg | 0x80, 0x00};  // Read flag = bit 7
uint8_t rx[2];
HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, HAL_MAX_DELAY);
HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);    // CS high
uint8_t value = rx[1];
```

---

## 5. I2C

Used for: MPU6050, BMP280 baro, VL53L0X ToF, OLED display.

```c
// Init: I2C1 400kHz (Fast Mode)
hi2c1.Init.ClockSpeed      = 400000;
hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;

// Write register
uint8_t data[2] = {reg_addr, value};
HAL_I2C_Master_Transmit(&hi2c1, (MPU_ADDR << 1), data, 2, HAL_MAX_DELAY);

// Read registers (burst — 14 bytes for MPU6050 accel+gyro)
HAL_I2C_Mem_Read(&hi2c1, (MPU_ADDR << 1),
                 MPU_REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                 buf, 14, HAL_MAX_DELAY);
```

---

## 6. DMA

Direct Memory Access — offloads CPU from data transfers. Critical for FC to maintain deterministic loop timing.

```c
// UART RX with circular DMA — never misses bytes
HAL_UART_Receive_DMA(&huart1, dma_buf, DMA_BUF_SIZE);

// SPI TX with DMA (non-blocking)
HAL_SPI_Transmit_DMA(&hspi1, tx_buf, len);

// DMA complete callback
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI1) {
        HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
        transfer_done = true;
    }
}
```

**DMA streams (STM32F411):**

| Peripheral | DMA | Stream | Channel |
|---|---|---|---|
| USART1 TX | DMA2 | Stream 7 | Ch 4 |
| USART1 RX | DMA2 | Stream 2 | Ch 4 |
| SPI1 TX | DMA2 | Stream 3 | Ch 3 |
| SPI1 RX | DMA2 | Stream 0 | Ch 3 |
| I2C1 TX | DMA1 | Stream 6 | Ch 1 |
| I2C1 RX | DMA1 | Stream 0 | Ch 1 |

---

## 7. Interrupts (NVIC / EXTI)

```c
// External interrupt on MPU6050 INT pin (data ready)
GPIO_InitStruct.Pin  = GPIO_PIN_0;
GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
GPIO_InitStruct.Pull = GPIO_PULLDOWN;
HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
HAL_NVIC_EnableIRQ(EXTI0_IRQn);

// Handler
void EXTI0_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == GPIO_PIN_0) {
        imu_data_ready = true;
    }
}
```

**Priority levels (lower number = higher priority):**
- 0: IMU data ready interrupt
- 1: ESC PWM timer
- 2: UART DMA
- 3: I2C
- 5+: Non-critical tasks

---

## 8. NVS / Flash Storage (ESP32-S3)

ESP32-S3 uses NVS (Non-Volatile Storage) for persistent config, unlike STM32 which uses internal flash pages.

```c
// ESP32 NVS (Arduino framework)
#include <Preferences.h>
Preferences prefs;

// Write PID gains to NVS
prefs.begin("fc_config", false);
prefs.putFloat("roll_p", 0.15f);
prefs.putFloat("roll_i", 0.05f);
prefs.end();

// Read back
prefs.begin("fc_config", true);
float roll_p = prefs.getFloat("roll_p", 0.15f);  // default 0.15
prefs.end();
```

**STM32 Flash (EEPROM emulation):**
```c
// STM32 has no EEPROM — use flash page emulation
// HAL_FLASH_Unlock() → HAL_FLASH_Program() → HAL_FLASH_Lock()
// Or use EEPROM emulation library from ST AN2594
```

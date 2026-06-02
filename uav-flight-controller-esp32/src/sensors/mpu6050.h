/**
 * mpu6050.h — MPU6050 IMU Driver
 * Platform: ESP32-S3 (XIAO) / STM32 (via HAL I2C)
 * Interface: I2C
 *
 * SSN College of Engineering | Spartan Aero Club
 */

#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>

// ── I2C Address ──────────────────────────────────────────
#define MPU6050_ADDR_LOW   0x68   // AD0 = GND
#define MPU6050_ADDR_HIGH  0x69   // AD0 = VCC

// ── Registers ────────────────────────────────────────────
#define MPU_REG_PWR_MGMT_1    0x6B
#define MPU_REG_CONFIG        0x1A
#define MPU_REG_GYRO_CONFIG   0x1B
#define MPU_REG_ACCEL_CONFIG  0x1C
#define MPU_REG_ACCEL_XOUT_H  0x3B
#define MPU_REG_TEMP_OUT_H    0x41
#define MPU_REG_GYRO_XOUT_H   0x43
#define MPU_REG_WHO_AM_I      0x75

// ── Gyro full-scale range ────────────────────────────────
typedef enum {
  GYRO_FS_250DPS  = 0x00,
  GYRO_FS_500DPS  = 0x08,
  GYRO_FS_1000DPS = 0x10,
  GYRO_FS_2000DPS = 0x18
} gyro_fs_t;

// ── Accel full-scale range ───────────────────────────────
typedef enum {
  ACCEL_FS_2G  = 0x00,
  ACCEL_FS_4G  = 0x08,
  ACCEL_FS_8G  = 0x10,
  ACCEL_FS_16G = 0x18
} accel_fs_t;

// ── IMU Data Structure ───────────────────────────────────
struct ImuData {
  float ax, ay, az;    // Acceleration (m/s²)
  float gx, gy, gz;    // Angular rate (deg/s)
  float temp_c;        // Temperature (°C)
  uint32_t timestamp;  // millis()
};

// ── MPU6050 Class ─────────────────────────────────────────
class MPU6050 {
public:
  MPU6050(uint8_t addr = MPU6050_ADDR_LOW) : _addr(addr) {}

  bool begin(TwoWire &wire = Wire) {
    _wire = &wire;

    // Check WHO_AM_I
    uint8_t who = readReg(MPU_REG_WHO_AM_I);
    if (who != 0x68 && who != 0x72) {
      Serial.printf("[MPU6050] WHO_AM_I = 0x%02X — expected 0x68\n", who);
      Serial.println("[MPU6050] Check wiring: SDA/SCL, pull-ups (4.7kΩ), 3.3V power");
      return false;
    }

    // Wake up
    writeReg(MPU_REG_PWR_MGMT_1, 0x00);
    delay(100);

    // Set DLPF ~42Hz
    writeReg(MPU_REG_CONFIG, 0x03);

    // Set ranges
    setGyroRange(GYRO_FS_500DPS);
    setAccelRange(ACCEL_FS_4G);

    Serial.println("[MPU6050] Initialized OK");
    return true;
  }

  void setGyroRange(gyro_fs_t fs) {
    _gyro_scale = (fs == GYRO_FS_250DPS)  ? 131.0f :
                  (fs == GYRO_FS_500DPS)  ? 65.5f  :
                  (fs == GYRO_FS_1000DPS) ? 32.8f  : 16.4f;
    writeReg(MPU_REG_GYRO_CONFIG, (uint8_t)fs);
  }

  void setAccelRange(accel_fs_t fs) {
    _accel_scale = (fs == ACCEL_FS_2G) ? 16384.0f :
                   (fs == ACCEL_FS_4G) ? 8192.0f  :
                   (fs == ACCEL_FS_8G) ? 4096.0f  : 2048.0f;
    writeReg(MPU_REG_ACCEL_CONFIG, (uint8_t)fs);
  }

  bool read(ImuData &out) {
    uint8_t buf[14];
    if (!readRegs(MPU_REG_ACCEL_XOUT_H, buf, 14)) return false;

    int16_t raw_ax = (int16_t)(buf[0]  << 8 | buf[1]);
    int16_t raw_ay = (int16_t)(buf[2]  << 8 | buf[3]);
    int16_t raw_az = (int16_t)(buf[4]  << 8 | buf[5]);
    int16_t raw_t  = (int16_t)(buf[6]  << 8 | buf[7]);
    int16_t raw_gx = (int16_t)(buf[8]  << 8 | buf[9]);
    int16_t raw_gy = (int16_t)(buf[10] << 8 | buf[11]);
    int16_t raw_gz = (int16_t)(buf[12] << 8 | buf[13]);

    out.ax = raw_ax / _accel_scale * 9.81f;
    out.ay = raw_ay / _accel_scale * 9.81f;
    out.az = raw_az / _accel_scale * 9.81f;
    out.gx = raw_gx / _gyro_scale;
    out.gy = raw_gy / _gyro_scale;
    out.gz = raw_gz / _gyro_scale;
    out.temp_c = raw_t / 340.0f + 36.53f;
    out.timestamp = millis();

    return true;
  }

  // Calibrate gyro bias (keep still for ~2s)
  void calibrateGyro(uint16_t samples = 500) {
    Serial.println("[MPU6050] Calibrating gyro — keep still...");
    double sx = 0, sy = 0, sz = 0;
    ImuData d;
    for (uint16_t i = 0; i < samples; i++) {
      read(d);
      sx += d.gx; sy += d.gy; sz += d.gz;
      delay(4);
    }
    _gyro_bias_x = sx / samples;
    _gyro_bias_y = sy / samples;
    _gyro_bias_z = sz / samples;
    Serial.printf("[MPU6050] Bias: gx=%.3f gy=%.3f gz=%.3f deg/s\n",
                  _gyro_bias_x, _gyro_bias_y, _gyro_bias_z);
  }

  float gyroBiasX() { return _gyro_bias_x; }
  float gyroBiasY() { return _gyro_bias_y; }
  float gyroBiasZ() { return _gyro_bias_z; }

private:
  TwoWire *_wire;
  uint8_t _addr;
  float _gyro_scale = 65.5f;
  float _accel_scale = 8192.0f;
  float _gyro_bias_x = 0, _gyro_bias_y = 0, _gyro_bias_z = 0;

  void writeReg(uint8_t reg, uint8_t val) {
    _wire->beginTransmission(_addr);
    _wire->write(reg);
    _wire->write(val);
    _wire->endTransmission();
  }

  uint8_t readReg(uint8_t reg) {
    _wire->beginTransmission(_addr);
    _wire->write(reg);
    _wire->endTransmission(false);
    _wire->requestFrom(_addr, (uint8_t)1);
    return _wire->available() ? _wire->read() : 0xFF;
  }

  bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
    _wire->beginTransmission(_addr);
    _wire->write(reg);
    if (_wire->endTransmission(false) != 0) return false;
    _wire->requestFrom(_addr, len);
    for (uint8_t i = 0; i < len; i++) {
      buf[i] = _wire->available() ? _wire->read() : 0;
    }
    return true;
  }
};

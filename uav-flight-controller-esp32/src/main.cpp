/**
 * main.cpp — UAV Flight Controller Main Entry Point
 * Platform: XIAO ESP32-S3 (or STM32 Black Pill via PlatformIO env switch)
 *
 * Architecture:
 *   - 500Hz sensor read (MPU6050)
 *   - 500Hz Kalman filter update
 *   - 250Hz attitude PID
 *   - 50Hz  telemetry print
 *
 * SSN College of Engineering | Spartan Aero Club
 */

#include <Arduino.h>
#include <Wire.h>
#include "sensors/mpu6050.h"
#include "control/pid.h"
#include "utils/kalman.h"

// ── Pin Definitions (XIAO ESP32-S3) ──────────────────────
// XIAO ESP32-S3 pinout:
//   D0=GPIO1, D1=GPIO2, D2=GPIO3, D3=GPIO4
//   D4=GPIO5(SDA), D5=GPIO6(SCL)
//   D6=GPIO43(TX), D7=GPIO44(RX)
//   D8=GPIO7, D9=GPIO8, D10=GPIO9
//   A0=GPIO1, A1=GPIO2, A2=GPIO3, A3=GPIO4

#define PIN_MOTOR_1   D6   // Front-Right ESC signal
#define PIN_MOTOR_2   D7   // Front-Left  ESC signal
#define PIN_MOTOR_3   D8   // Rear-Right  ESC signal
#define PIN_MOTOR_4   D9   // Rear-Left   ESC signal
#define PIN_LED_BUILTIN 21  // XIAO ESP32-S3 built-in LED
#define PIN_SBUS_RX   D0   // SBUS / ELRS input

// ── I2C for XIAO ESP32-S3 ────────────────────────────────
#define IMU_SDA   5   // GPIO5
#define IMU_SCL   6   // GPIO6

// ── PWM (LEDC) Config ────────────────────────────────────
#define PWM_FREQ      400     // Hz — standard ESC update rate
#define PWM_BITS      12      // 12-bit resolution → 4096 steps
#define PWM_MIN_US    1000    // Microseconds — ESC minimum
#define PWM_MAX_US    2000    // Microseconds — ESC maximum
#define PWM_PERIOD_US 2500    // 1/400Hz = 2500µs

// ── Objects ───────────────────────────────────────────────
MPU6050 imu;
KalmanFilter kalmanRoll, kalmanPitch;
AttitudeController attCtrl;

// ── State ─────────────────────────────────────────────────
struct FCState {
  float roll, pitch, yaw;       // Estimated angles (deg)
  float roll_r, pitch_r, yaw_r; // Rates (deg/s)
  bool  armed;
  uint32_t loop_count;
  float loop_dt;
};
FCState fc = {};

// ── Timing ────────────────────────────────────────────────
uint32_t lastSensorUs = 0;
uint32_t lastTelemetryMs = 0;
uint32_t lastArmedLedMs = 0;

// ── Motor PWM via LEDC ───────────────────────────────────

void motorSetup() {
  // LEDC channels 0–3 for 4 motors
  const uint8_t pins[] = {PIN_MOTOR_1, PIN_MOTOR_2, PIN_MOTOR_3, PIN_MOTOR_4};
  for (int i = 0; i < 4; i++) {
    ledcSetup(i, PWM_FREQ, PWM_BITS);
    ledcAttachPin(pins[i], i);
    // Set to min throttle (1000µs)
    uint32_t duty = (uint32_t)((1000.0f / PWM_PERIOD_US) * ((1 << PWM_BITS) - 1));
    ledcWrite(i, duty);
  }
}

void motorWrite(int ch, float throttle_01) {
  // throttle_01: 0.0 = 1000µs, 1.0 = 2000µs
  float us = PWM_MIN_US + throttle_01 * (PWM_MAX_US - PWM_MIN_US);
  us = constrain(us, (float)PWM_MIN_US, (float)PWM_MAX_US);
  uint32_t duty = (uint32_t)((us / PWM_PERIOD_US) * ((1 << PWM_BITS) - 1));
  ledcWrite(ch, duty);
}

void motorsDisarm() {
  for (int i = 0; i < 4; i++) motorWrite(i, 0.0f);
}

// ── Setup ─────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println(F("\n[BOOT] UAV Flight Controller v1.0"));
  Serial.println(F("[BOOT] XIAO ESP32-S3 | Spartan Aero Club"));

  pinMode(PIN_LED_BUILTIN, OUTPUT);
  digitalWrite(PIN_LED_BUILTIN, HIGH);

  // I2C
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);   // 400kHz fast mode

  // IMU
  if (!imu.begin(Wire)) {
    Serial.println(F("[FATAL] IMU init failed — check wiring"));
    while (true) {
      digitalWrite(PIN_LED_BUILTIN, !digitalRead(PIN_LED_BUILTIN));
      delay(100);
    }
  }
  imu.setGyroRange(GYRO_FS_500DPS);
  imu.setAccelRange(ACCEL_FS_4G);
  imu.calibrateGyro(500);

  // Motor PWM
  motorSetup();
  Serial.println(F("[MOTOR] ESC signal outputs initialized at 1000µs"));

  // ESC arming sequence (send 1000µs for 2s)
  Serial.println(F("[ESC] Sending arm signal (2s)..."));
  delay(2000);
  Serial.println(F("[ESC] Armed"));

  fc.armed = false;
  Serial.println(F("[FC] Ready — waiting for throttle > 5% to arm"));
  digitalWrite(PIN_LED_BUILTIN, LOW);
}

// ── Main Loop ─────────────────────────────────────────────

void loop() {
  uint32_t now_us = micros();
  float dt = (now_us - lastSensorUs) / 1e6f;

  if (dt < 0.002f) return;  // Enforce 500Hz max
  lastSensorUs = now_us;
  fc.loop_dt = dt;
  fc.loop_count++;

  // ── IMU Read ──────────────────────────────────────────
  ImuData raw;
  if (!imu.read(raw)) return;

  // ── Angle estimation (Kalman) ─────────────────────────
  // Accel-derived angles (pitch from asin, roll from atan2)
  float accel_roll  = atan2f(raw.ay, raw.az) * 180.0f / PI;
  float accel_pitch = atan2f(-raw.ax,
    sqrtf(raw.ay * raw.ay + raw.az * raw.az)) * 180.0f / PI;

  float gx_corr = raw.gx - imu.gyroBiasX();
  float gy_corr = raw.gy - imu.gyroBiasY();
  float gz_corr = raw.gz - imu.gyroBiasZ();

  fc.roll   = kalmanRoll.update(accel_roll,  gx_corr, dt);
  fc.pitch  = kalmanPitch.update(accel_pitch, gy_corr, dt);
  fc.yaw   += gz_corr * dt;   // Gyro integration only for yaw (no mag)

  fc.roll_r  = gx_corr;
  fc.pitch_r = gy_corr;
  fc.yaw_r   = gz_corr;

  // ── Flight Control (armed only) ───────────────────────
  if (fc.armed) {
    // Placeholder setpoint — in real use, read from RC receiver
    AttitudeSetpoint sp = {0.0f, 0.0f, 0.0f, 0.0f};  // Hover level, zero throttle

    MotorOutput out = attCtrl.compute(
      sp,
      fc.roll, fc.pitch,
      fc.roll_r, fc.pitch_r, fc.yaw_r,
      dt
    );

    motorWrite(0, out.m1);
    motorWrite(1, out.m2);
    motorWrite(2, out.m3);
    motorWrite(3, out.m4);

    // Blink LED while armed
    if (millis() - lastArmedLedMs > 500) {
      lastArmedLedMs = millis();
      digitalWrite(PIN_LED_BUILTIN, !digitalRead(PIN_LED_BUILTIN));
    }
  } else {
    motorsDisarm();
    attCtrl.reset();
  }

  // ── Telemetry @ 50Hz ─────────────────────────────────
  if (millis() - lastTelemetryMs >= 20) {
    lastTelemetryMs = millis();

    Serial.printf("IMU  roll=%+6.1f  pitch=%+6.1f  yaw=%+7.1f  |"
                  "  gx=%+6.1f  gy=%+6.1f  gz=%+6.1f  |"
                  "  dt=%.3fms  arm=%d  loop=%lu\n",
                  fc.roll, fc.pitch, fc.yaw,
                  fc.roll_r, fc.pitch_r, fc.yaw_r,
                  dt * 1000.0f, fc.armed, fc.loop_count);
  }
}

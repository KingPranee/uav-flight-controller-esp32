/**
 * pid.h — Cascaded PID Attitude Controller
 * Platform: ESP32-S3 / STM32
 * 
 * Architecture: P (angle) → PID (rate) → Motor Mix
 * SSN College of Engineering | Spartan Aero Club
 */

#pragma once
#include <stdint.h>

// ── PID Configuration ─────────────────────────────────────
struct PIDConfig {
  float kp, ki, kd;
  float i_limit;      // Anti-windup clamp
  float out_limit;    // Output clamp
};

// Default gains (tune per-airframe)
static const PIDConfig DEFAULT_ROLL_RATE  = {0.15f, 0.05f, 0.002f, 50.0f, 400.0f};
static const PIDConfig DEFAULT_PITCH_RATE = {0.15f, 0.05f, 0.002f, 50.0f, 400.0f};
static const PIDConfig DEFAULT_YAW_RATE   = {0.20f, 0.05f, 0.000f, 50.0f, 400.0f};
static const PIDConfig DEFAULT_ROLL_ANGLE = {4.5f,  0.0f,  0.0f,   0.0f,  300.0f};
static const PIDConfig DEFAULT_PITCH_ANGLE= {4.5f,  0.0f,  0.0f,   0.0f,  300.0f};

// ── PID Controller ────────────────────────────────────────
class PID {
public:
  PID() = default;
  PID(const PIDConfig &cfg) : _cfg(cfg) {}

  void setConfig(const PIDConfig &cfg) { _cfg = cfg; }
  void reset() { _integral = 0; _prev_error = 0; _initialized = false; }

  float compute(float setpoint, float measured, float dt) {
    if (dt <= 0 || dt > 0.5f) return 0;  // Guard against bad dt

    float error = setpoint - measured;

    // Integral with anti-windup
    _integral += error * dt;
    _integral = constrain_f(_integral, -_cfg.i_limit, _cfg.i_limit);

    // Derivative (on measurement to avoid setpoint kick)
    float derivative = 0;
    if (_initialized) {
      derivative = -(measured - _prev_measured) / dt;
    }

    float output = _cfg.kp * error
                 + _cfg.ki * _integral
                 + _cfg.kd * derivative;

    output = constrain_f(output, -_cfg.out_limit, _cfg.out_limit);

    _prev_error    = error;
    _prev_measured = measured;
    _initialized   = true;

    return output;
  }

private:
  PIDConfig _cfg = {0, 0, 0, 0, 0};
  float _integral = 0;
  float _prev_error = 0;
  float _prev_measured = 0;
  bool  _initialized = false;

  float constrain_f(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
  }
};

// ── Cascaded Attitude Controller ──────────────────────────
struct AttitudeSetpoint {
  float roll_deg;    // Desired roll angle (degrees)
  float pitch_deg;   // Desired pitch angle (degrees)
  float yaw_rate;    // Desired yaw rate (deg/s)
  float throttle;    // Normalized throttle 0.0–1.0
};

struct MotorOutput {
  float m1, m2, m3, m4;  // Normalized 0.0–1.0 (PWM: 1000–2000µs)
};

class AttitudeController {
public:
  AttitudeController() {
    _roll_angle_pid.setConfig(DEFAULT_ROLL_ANGLE);
    _pitch_angle_pid.setConfig(DEFAULT_PITCH_ANGLE);
    _roll_rate_pid.setConfig(DEFAULT_ROLL_RATE);
    _pitch_rate_pid.setConfig(DEFAULT_PITCH_RATE);
    _yaw_rate_pid.setConfig(DEFAULT_YAW_RATE);
  }

  void reset() {
    _roll_angle_pid.reset();
    _pitch_angle_pid.reset();
    _roll_rate_pid.reset();
    _pitch_rate_pid.reset();
    _yaw_rate_pid.reset();
  }

  /**
   * Compute motor outputs from attitude setpoint + current IMU state.
   * 
   * @param sp       Desired attitude setpoint
   * @param roll     Current roll angle (deg)
   * @param pitch    Current pitch angle (deg)
   * @param roll_r   Current roll rate (deg/s)
   * @param pitch_r  Current pitch rate (deg/s)
   * @param yaw_r    Current yaw rate (deg/s)
   * @param dt       Loop time (seconds)
   */
  MotorOutput compute(
    const AttitudeSetpoint &sp,
    float roll, float pitch,
    float roll_r, float pitch_r, float yaw_r,
    float dt
  ) {
    // Outer loop: angle → desired rate
    float desired_roll_rate  = _roll_angle_pid.compute(sp.roll_deg,  roll,  dt);
    float desired_pitch_rate = _pitch_angle_pid.compute(sp.pitch_deg, pitch, dt);

    // Inner loop: rate → torque command
    float roll_cmd  = _roll_rate_pid.compute(desired_roll_rate,  roll_r,  dt);
    float pitch_cmd = _pitch_rate_pid.compute(desired_pitch_rate, pitch_r, dt);
    float yaw_cmd   = _yaw_rate_pid.compute(sp.yaw_rate,         yaw_r,   dt);

    // ── X-frame motor mix ─────────────────────────────
    // Motor layout (top view):
    //   M1(CW) ---front--- M2(CCW)
    //      |                |
    //   M4(CCW)---rear---- M3(CW)
    //
    float t = sp.throttle;
    MotorOutput out;
    out.m1 = t - pitch_cmd + roll_cmd - yaw_cmd;  // FR
    out.m2 = t - pitch_cmd - roll_cmd + yaw_cmd;  // FL
    out.m3 = t + pitch_cmd - roll_cmd - yaw_cmd;  // RR
    out.m4 = t + pitch_cmd + roll_cmd + yaw_cmd;  // RL

    // Normalize to 0.0–1.0
    out.m1 = clamp01(out.m1);
    out.m2 = clamp01(out.m2);
    out.m3 = clamp01(out.m3);
    out.m4 = clamp01(out.m4);

    return out;
  }

private:
  PID _roll_angle_pid, _pitch_angle_pid;
  PID _roll_rate_pid, _pitch_rate_pid, _yaw_rate_pid;

  float clamp01(float v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }
};

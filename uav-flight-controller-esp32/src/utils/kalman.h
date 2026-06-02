/**
 * kalman.h — Simple 1-D Kalman Filter
 * Used for sensor fusion (accel + gyro angle estimation)
 * Platform: ESP32-S3 / STM32 / Arduino
 *
 * SSN College of Engineering | Spartan Aero Club
 */

#pragma once
#include <stdint.h>

class KalmanFilter {
public:
  /**
   * @param q_angle    Process noise variance for angle
   * @param q_bias     Process noise variance for gyro bias
   * @param r_measure  Measurement noise variance
   */
  KalmanFilter(float q_angle = 0.001f,
               float q_bias  = 0.003f,
               float r_measure = 0.03f)
    : _Q_angle(q_angle), _Q_bias(q_bias), _R_measure(r_measure)
  {
    _angle = 0; _bias = 0;
    _P[0][0] = 0; _P[0][1] = 0;
    _P[1][0] = 0; _P[1][1] = 0;
  }

  /**
   * Update filter with new gyro rate and accelerometer angle.
   * @param newAngle  Angle from accelerometer (degrees)
   * @param newRate   Angular rate from gyro (deg/s)
   * @param dt        Time step (seconds)
   * @return          Fused angle estimate (degrees)
   */
  float update(float newAngle, float newRate, float dt) {
    // Predict
    float rate = newRate - _bias;
    _angle += dt * rate;

    _P[0][0] += dt * (dt * _P[1][1] - _P[0][1] - _P[1][0] + _Q_angle);
    _P[0][1] -= dt * _P[1][1];
    _P[1][0] -= dt * _P[1][1];
    _P[1][1] += _Q_bias * dt;

    // Update
    float S = _P[0][0] + _R_measure;
    float K[2];
    K[0] = _P[0][0] / S;
    K[1] = _P[1][0] / S;

    float y = newAngle - _angle;
    _angle += K[0] * y;
    _bias  += K[1] * y;

    float P00_temp = _P[0][0];
    float P01_temp = _P[0][1];
    _P[0][0] -= K[0] * P00_temp;
    _P[0][1] -= K[0] * P01_temp;
    _P[1][0] -= K[1] * P00_temp;
    _P[1][1] -= K[1] * P01_temp;

    return _angle;
  }

  void setAngle(float angle) { _angle = angle; }
  float getAngle() const { return _angle; }
  float getBias()  const { return _bias; }

private:
  float _Q_angle, _Q_bias, _R_measure;
  float _angle, _bias;
  float _P[2][2];
};

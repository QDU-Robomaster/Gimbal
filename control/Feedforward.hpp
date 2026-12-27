#pragma once
#include <algorithm>
#include <cmath>

struct Feedforward {
  float fc = 0;
  float smooth_rate = 0.03f;
  float error_gain = 3;
  bool reference_damping = false;
  float base_tau = 0.05f;

  float Coulomb(float rate) const {
    return fc && smooth_rate > 0 ? fc * std::tanh(rate / smooth_rate) : 0;
  }

  float JointRate(float target, float gyro_z, float pitch, float motor_rate,
                  float dt) {
    if (!reference_damping) return motor_rate;
    if (base_tau <= 0) return target;
    const float chassis = gyro_z / std::max(std::cos(pitch), 0.2f) - motor_rate;
    chassis_rate += dt / (base_tau + dt) * (chassis - chassis_rate);
    return target - chassis_rate;
  }

  static float Inertia(float j, float target, float previous, float dt) {
    return j * (target - previous) / dt;
  }
  static float Gravity(float lc, float pitch, float theta) {
    return -lc * std::sin(pitch + theta);
  }
  float chassis_rate = 0;
};

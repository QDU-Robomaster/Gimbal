#pragma once
#include <algorithm>
#include <cmath>

struct Feedforward {
  float fc = 0;
  float smooth_rate = 0.03f;
  float error_gain = 3;
  float base_tau = 0.05f;

  float Coulomb(float rate) const {
    return fc && smooth_rate > 0 ? fc * std::tanh(rate / smooth_rate) : 0;
  }

  float EstimateChassisRate(float gyro_z, float pitch, float motor_rate,
                            float dt) {
    if (base_tau <= 0) return 0;
    const float imu_rate = gyro_z / std::max(std::cos(pitch), 0.2f);
    chassis_rate += dt / (base_tau + dt) * (imu_rate - motor_rate - chassis_rate);
    return chassis_rate;
  }

  float chassis_rate = 0;
};

#pragma once
#include <algorithm>
#include <cmath>

#include "control/DoubleYawLQR.hpp"

// Adapted from Kevin79111/Doubleyaw LQR (Apache-2.0). See README.
class DoubleYaw {
 public:
  struct Param {
    DoubleYawLQR lqr{};
    float accel_gain = 1.f;
    float accel_limit = 0.1f;
    float small_limit = 2.223f, big_limit = 10.f;
    float small_temp = 75.f, big_temp = 90.f;
  };
  explicit DoubleYaw(const Param& p) : param_(p) {}
  DoubleYawLQR::Torque Calculate(DoubleYawLQR::State state,
                                 float inertia_torque, float small_temp,
                                 float big_temp) {
    state_ = state;
    auto torque = param_.lqr.Calculate(state);
    // Reserve room on both motors for the equal and opposite increments.
    const float room = std::min({param_.accel_limit,
                                 param_.small_limit - std::abs(torque.small),
                                 param_.big_limit - std::abs(torque.big)});
    accel_ff_ =
        room > 0 && small_temp <= param_.small_temp &&
                big_temp <= param_.big_temp
            ? std::clamp(param_.accel_gain * inertia_torque, -room, room)
            : 0.f;
    return {torque.big - accel_ff_, torque.small + accel_ff_};
  }

 private:
  Param param_;
  DoubleYawLQR::State state_{};
  float accel_ff_ = 0;
};

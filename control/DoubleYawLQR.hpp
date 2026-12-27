#pragma once

// Kevin79111/Doubleyaw LQR, 62cc6c7. Gains are in motor coordinates.
struct DoubleYawLQR {
  float k11 = -21.556650840036f, k12 = 23.241390282658f, k13 = -1.024814483287f,
        k14 = -0.160139439021f;
  float k21 = -19.517288613947f, k22 = 0, k23 = -0.075953423467f,
        k24 = -0.489239075055f;
  struct State {
    float yaw_error, small_offset, big_rate, rate_error;
  };
  struct Torque {
    float big, small;
  };
  constexpr Torque Calculate(const State& e) const {
    return {-(k11 * e.yaw_error + k12 * e.small_offset + k13 * e.big_rate +
              k14 * e.rate_error),
            k21 * e.yaw_error + k22 * e.small_offset + k23 * e.big_rate +
                k24 * e.rate_error};
  }
};

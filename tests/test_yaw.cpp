#include <cassert>
#include <cmath>

#include "DoubleYaw.hpp"
#include "control/Feedforward.hpp"

int main() {
  DoubleYaw d(
      {.lqr = {1, 2, 3, 4, 5, 0, 7, 8}, .small_limit = 100, .big_limit = 100});
  auto t = d.Calculate({1, 2, 3, 4}, 0, 25, 25);
  assert(t.big == -30 && t.small == 58);
  t = d.Calculate({0, 1, 0, 0}, 1, 25, 25);
  assert(t.big == -2.1f && t.small == 0.1f);
  t = d.Calculate({0, 0, 0, 0}, 1, 76, 25);
  assert(t.big == 0 && t.small == 0);
  // Default filter, 1 ms loop. IMU yaw rate 4, motor rate 2 rad/s.
  Feedforward ff;
  assert(std::abs(ff.EstimateChassisRate(4, 0, 2, .001f) - 2.f / 51) < 1e-6f);
  for (int i = 0; i < 1000; ++i) ff.EstimateChassisRate(4, 0, 2, .001f);
  assert(std::abs(ff.chassis_rate - 2) < 1e-5f);

  // At 60 degrees of pitch, gyro Z reads half the world yaw rate.
  Feedforward tilted;
  assert(std::abs(tilted.EstimateChassisRate(2, 1.04719755f, 4, .002f)) < 1e-6f);
  assert(tilted.EstimateChassisRate(0, 0, 2, .002f) < 0);
  tilted.base_tau = 0;
  assert(tilted.EstimateChassisRate(4, 0, 2, .001f) == 0);
}

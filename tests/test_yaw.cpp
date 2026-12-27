#include <cassert>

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
  Feedforward ff;
  assert(ff.JointRate(3, 4, 0, 2, .001f) == 2);
  ff.reference_damping = true;
  ff.base_tau = .001f;
  assert(ff.JointRate(4, 4, 0, 2, .001f) == 3);
  ff.base_tau = 0;
  assert(ff.JointRate(4, 4, 0, 2, .001f) == 4);
}

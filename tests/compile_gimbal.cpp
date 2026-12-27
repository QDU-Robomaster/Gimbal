#include "Gimbal.hpp"

// Compile-only coverage for both the legacy and selectable interfaces.
void CheckConfig(CMD& cmd, Motor& pitch, Motor& yaw, Motor& extra,
                 Gimbal::Param p) {
  Gimbal ordinary(cmd, pitch, yaw, nullptr, p);
  Gimbal folding(cmd, pitch, yaw, nullptr, p, Gimbal::Type::FOLD, &extra,
                 {.controller = Gimbal::YawController::LQR});
  Gimbal dual(cmd, pitch, yaw, nullptr, p, Gimbal::Type::DOUBLE_YAW, &extra);
#if __has_include("EISMC.hpp")
  Gimbal sliding(cmd, pitch, yaw, nullptr, p, Gimbal::Type::NORMAL, nullptr,
                 {.controller = Gimbal::YawController::SMC});
#endif
}

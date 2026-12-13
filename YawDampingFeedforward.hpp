#pragma once

#include <algorithm>
#include <cmath>

/**
 * @brief Yaw 粘滞摩擦前馈。以世界系参考速度减去底盘速度估计，得到关节参考速度。
 *        Yaw viscous friction feedforward based on the reference joint velocity.
 */
class YawDampingFeedforward
{
 public:
  YawDampingFeedforward(float damping, float base_tau)
      : damping_(damping), base_tau_(base_tau)
  {
  }

  float Calculate(float yaw_reference, float pitch, float gyro_yaw, float motor_omega,
                  float dt)
  {
    if (damping_ == 0.0f)
    {
      return 0.0f;
    }
    if (base_tau_ > 0.0f && dt > 0.0f && std::isfinite(dt))
    {
      // ZYX yaw rate, assuming small roll, as in NeckGimbal.
      constexpr float MIN_COS_PITCH = 0.2f;
      const float yaw_world = gyro_yaw / std::max(std::cos(pitch), MIN_COS_PITCH);
      const float base_rate = yaw_world - motor_omega;
      if (std::isfinite(base_rate))
      {
        base_omega_ += dt / (base_tau_ + dt) * (base_rate - base_omega_);
      }
    }
    return damping_ * (yaw_reference - base_omega_);
  }

 private:
  const float damping_;
  const float base_tau_;
  float base_omega_ = 0.0f;
};

#pragma once

struct YawLQR {
  float k_theta = 0;  ///< 角度误差增益，对应 K(1) (N·m/rad)
  ///< Angle-error gain K(1) (N·m/rad)
  float k_omega = 0;  ///< 角速度误差增益，对应 K(2) (N·m·s/rad)
  ///< Angular-velocity-error gain K(2) (N·m·s/rad)

  /**
   * @brief 根据角度和角速度误差计算 yaw 轴 LQR 反馈力矩。
   *        Compute yaw LQR feedback torque from angle and angular-velocity
   * errors.
   *
   * @param angle_error 目标角度减实测角度 (rad)。
   *                    Reference angle minus measured angle (rad).
   * @param omega_error 目标角速度减实测角速度 (rad/s)。
   *                    Reference angular velocity minus measured angular
   * velocity (rad/s).
   * @return yaw LQR 反馈力矩 (N·m)。
   *         Yaw LQR feedback torque (N·m).
   */
  constexpr float CalculateFeedback(float angle_error,
                                    float omega_error) const {
    return k_theta * angle_error + k_omega * omega_error;
  }
};

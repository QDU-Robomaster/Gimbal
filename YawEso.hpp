#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>

struct YawEsoParam
{
  float bandwidth = 0.0f;  ///< 观测器带宽 (rad/s)，为 0 时关闭观测器
  ///< Observer bandwidth (rad/s). Zero disables the observer
  float comp_gain = 0.0f;  ///< 扰动补偿比例 [0, 1]，为 0 时仅观测
  ///< Fraction of the estimated disturbance to cancel [0, 1]. Zero enables observation only
  float comp_limit = 0.0f;  ///< 补偿力矩绝对值上限 (N·m)，为 0 时关闭补偿
  ///< Compensation torque magnitude limit (N·m). Zero disables compensation
};

/**
 * @brief yaw 轴三阶离散 LESO，由 yaw 欧拉角和上一拍力矩指令估计扰动。
 *        Third-order discrete yaw LESO that estimates disturbance from the measured
 *        yaw Euler angle and the torque applied to the inertia.
 */
class YawEso
{
 public:
  explicit YawEso(const YawEsoParam& param) : param_(param) {}

  /**
   * @brief 清除扰动估计和补偿，下次有效采样重新初始化角度和角速度。
   *        Clear the disturbance estimate and compensation, and reinitialize the
   *        angle and angular velocity at the next valid sample.
   */
  void Reset()
  {
    initialized_ = false;
    z3_ = 0.0f;
    disturbance_torque_ = 0.0f;
    compensation_torque_ = 0.0f;
  }

  /**
   * @brief 更新观测器并返回限幅后的反向补偿力矩。
   *        Update the observer and return the bounded opposing compensation torque.
   *
   * @param angle 当前 yaw 欧拉角 (rad)。
   *              Measured yaw Euler angle (rad).
   * @param omega 用于初始化的 yaw 角速度 (rad/s)。
   *              Measured yaw angular velocity for initialization (rad/s).
   * @param previous_torque 扣除名义负载后作用在惯量上的力矩 (N·m)。
   *                        Torque applied to the inertia after subtracting nominal loads (N·m).
   * @param inertia yaw 轴转动惯量 (kg·m^2)。
   *                Yaw moment of inertia (kg·m^2).
   * @param dt 控制周期 (s)。
   *           Control period (s).
   * @return 要叠加到 yaw 输出的补偿力矩 (N·m)。
   *         Compensation torque to add to the yaw output (N·m).
   */
  float Update(float angle, float omega, float previous_torque, float inertia,
               float dt)
  {
    const float BANDWIDTH = param_.bandwidth;
    if (!(BANDWIDTH > 0.0f))
    {
      return 0.0f;
    }
    if (!std::isfinite(BANDWIDTH) || !std::isfinite(angle) ||
        !std::isfinite(omega) || !std::isfinite(previous_torque) ||
        !std::isfinite(inertia) || inertia <= 0.0f || !(dt > 0.0f && dt <= 0.02f))
    {
      Reset();
      return 0.0f;
    }
    if (!initialized_)
    {
      z1_ = angle;
      z2_ = omega;
      initialized_ = true;
      return 0.0f;
    }

    constexpr float TWO_PI = 2.0f * std::numbers::pi_v<float>;
    const float ACCEL = previous_torque / inertia + z3_;
    const float PREDICTED_ANGLE = z1_ + dt * (z2_ + 0.5f * dt * ACCEL);
    const float ERROR = std::remainder(angle - PREDICTED_ANGLE, TWO_PI);

    // 将三个离散观测器极点置于 exp(-bandwidth * dt)。
    // Place the three discrete observer poles at exp(-bandwidth * dt).
    const float ONE_MINUS_POLE = -std::expm1(-BANDWIDTH * dt);
    const float POLE = 1.0f - ONE_MINUS_POLE;
    const float RATE = ONE_MINUS_POLE / dt;
    const float L1 = ONE_MINUS_POLE * (1.0f + POLE + POLE * POLE);
    const float L2 = 1.5f * RATE * ONE_MINUS_POLE * (1.0f + POLE);
    const float L3 = RATE * RATE * ONE_MINUS_POLE;
    z1_ = std::remainder(PREDICTED_ANGLE + L1 * ERROR, TWO_PI);
    z2_ += dt * ACCEL + L2 * ERROR;
    z3_ += L3 * ERROR;
    disturbance_torque_ = inertia * z3_;

    if (!std::isfinite(z1_) || !std::isfinite(z2_) ||
        !std::isfinite(disturbance_torque_))
    {
      Reset();
      return 0.0f;
    }

    const float GAIN = param_.comp_gain;
    const float LIMIT = param_.comp_limit;
    compensation_torque_ =
        (GAIN > 0.0f && GAIN <= 1.0f && LIMIT > 0.0f && std::isfinite(LIMIT))
            ? std::clamp(-GAIN * disturbance_torque_, -LIMIT, LIMIT)
            : 0.0f;
    return compensation_torque_;
  }

 private:
  YawEsoParam param_;
  float z1_ = 0.0f;  ///< yaw 角度估计 (rad)
  ///< Estimated yaw angle (rad)
  float z2_ = 0.0f;  ///< yaw 角速度估计 (rad/s)
  ///< Estimated yaw angular velocity (rad/s)
  float z3_ = 0.0f;  ///< 扰动引起的角加速度估计 (rad/s²)
  ///< Estimated angular acceleration due to disturbance (rad/s²)
  float disturbance_torque_ = 0.0f;
  float compensation_torque_ = 0.0f;
  bool initialized_ = false;
};

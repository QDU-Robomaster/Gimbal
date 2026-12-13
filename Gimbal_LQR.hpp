#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>

#include "CMD.hpp"
#include "Motor.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

class Referee;

/**
 * @brief 云台控制模块，pitch 使用串级 PID，yaw 使用单轴 LQR 并支持 LESO 补偿。
 *        Gimbal control module with cascaded PID on pitch and single-axis LQR
 *        with optional LESO compensation on yaw.
 */
class Gimbal_LQR
{
 public:
  /**
   * @brief 云台模式事件。
   *        Gimbal mode events.
   */
  enum class Mode : uint8_t
  {
    SET_MODE_RELAX,           ///< 放松：失能电机，目标清零
                              ///< Relax: motors disabled, targets cleared
    SET_MODE_COMMON,          ///< 常规控制
                              ///< Normal control
    SET_MODE_AUTOPATROL,      ///< 自动巡逻
                              ///< Automatic patrol
    SET_MODE_LOW_SENSITIVITY  ///< 低灵敏度：操作员输入乘以 0.1
                              ///< Low sensitivity: operator input scaled by 0.1
  };

  /**
   * @brief yaw 轴线性扩张状态观测器配置。
   *        Yaw linear extended state observer configuration.
   */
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
   * @brief 云台配置参数。
   *        Gimbal configuration parameters.
   */
  struct Param
  {
    uint32_t task_stack_depth = 2048;
    LibXR::PID<float>::Param pid_pit_angle = {.k = 0.0f};
    LibXR::PID<float>::Param pid_pit_omega = {.k = 0.0f};
    float pit_max_angle = 0.0f;
    float pit_min_angle = 0.0f;
    float pit_lc = 0.0f;
    float pit_theta = 0.0f;
    float yaw_k = 0.0f;
    float j_pit = 0.0f;
    float j_yaw = 0.0f;
    float pit_zero = 0.0f;
    float yaw_zero = 0.0f;
    float patrol_range = 0.0f;
    float patrol_omega = 0.0f;
    bool reverse_flag = false;
    LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::MEDIUM;
    const char* euler_topic_name = "ahrs_euler";  ///< 订阅的云台姿态欧拉角 Topic 名称
    ///< Name of the subscribed gimbal Euler angle Topic
    const char* gyro_topic_name = "bmi088_gyro";  ///< 订阅的云台角速度 Topic 名称
    ///< Name of the subscribed gimbal angular velocity Topic
    const char* gimbal_cmd_topic_name = "gimbal_cmd";  ///< 订阅的云台控制命令 Topic 名称
    ///< Name of the subscribed gimbal command Topic
    float yaw_fc = 0.0f;  ///< yaw 库仑摩擦补偿幅值 (N·m)，为 0 时关闭补偿
    ///< Yaw Coulomb friction compensation magnitude (N·m). Zero disables compensation
    float yaw_fc_smooth_rate = 0.03f;  ///< tanh 平滑区的角速度尺度 (rad/s)
    ///< Angular-velocity scale of the tanh transition (rad/s)
    float yaw_fc_error_gain = 3.0f;  ///< yaw 角度误差到补偿角速度的系数 (1/s)
    ///< Gain mapping yaw angle error to compensation angular velocity (1/s)
    YawEsoParam yaw_eso{};  ///< yaw 轴 LESO 配置
    ///< Yaw LESO configuration
    float yaw_base_tau = 0.05f;  ///< 底盘 yaw 角速度低通时间常数 (s) / Base yaw-rate filter time constant (s).
  };

  /**
   * @brief yaw 轴 LQR 增益，按 MATLAB 输出 K 的顺序填写。
   *        Yaw LQR gains in the order returned by MATLAB in K.
   */
  struct Gains
  {
    float k_theta;  ///< 角度误差增益，对应 K(1) (N·m/rad)
    ///< Angle-error gain K(1) (N·m/rad)
    float k_omega;  ///< 角速度误差增益，对应 K(2) (N·m·s/rad)
    ///< Angular-velocity-error gain K(2) (N·m·s/rad)

    /**
     * @brief 根据角度和角速度误差计算 yaw 轴 LQR 反馈力矩。
     *        Compute yaw LQR feedback torque from angle and angular-velocity errors.
     *
     * @param angle_error 目标角度减实测角度 (rad)。
     *                    Reference angle minus measured angle (rad).
     * @param omega_error 目标角速度减实测角速度 (rad/s)。
     *                    Reference angular velocity minus measured angular velocity (rad/s).
     * @return yaw LQR 反馈力矩 (N·m)。
     *         Yaw LQR feedback torque (N·m).
     */
    constexpr float CalculateFeedback(float angle_error, float omega_error) const
    {
      return k_theta * angle_error + k_omega * omega_error;
    }
  };

  /**
   * @brief 构造云台，创建控制线程并注册模式事件。
   *        Construct the gimbal, create its control thread and register mode events.
   *
   * @param cmd 命令模块实例。
   *            Command module instance.
   * @param motor_pit pitch 轴电机。
   *                  Pitch axis motor.
   * @param motor_yaw yaw 轴电机。
   *                  Yaw axis motor.
   * @param referee Referee 实例指针。
   *                Pointer to a Referee instance.
   * @param param 云台配置参数。
   *              Gimbal configuration parameters.
   * @param yaw_lqr yaw 轴 LQR 增益。
   *                Yaw LQR gains.
   */
  Gimbal_LQR(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
             const Param& param, const Gains& yaw_lqr)
      : cmd_(cmd),
        yaw_lqr_(yaw_lqr),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        motor_yaw_(&motor_yaw),
        motor_pit_(&motor_pit),
        pit_max_angle_(param.pit_max_angle),
        pit_min_angle_(param.pit_min_angle),
        pit_lc_(param.pit_lc),
        pit_theta_(param.pit_theta),
        yaw_k_(param.yaw_k),
        yaw_base_tau_(param.yaw_base_tau),
        yaw_eso_(param.yaw_eso),
        yaw_fc_(param.yaw_fc),
        yaw_fc_smooth_rate_(param.yaw_fc_smooth_rate),
        yaw_fc_error_gain_(param.yaw_fc_error_gain),
        j_pit_(param.j_pit),
        j_yaw_(param.j_yaw),
        pit_zero_(param.pit_zero),
        yaw_zero_(param.yaw_zero),
        patrol_range_(param.patrol_range),
        patrol_omega_(param.patrol_omega),
        reverse_flag_(param.reverse_flag ? 1.0f : -1.0f),
        euler_topic_name_(param.euler_topic_name),
        gyro_topic_name_(param.gyro_topic_name),
        gimbal_cmd_topic_name_(param.gimbal_cmd_topic_name),
        referee_(referee)
  {
    UNUSED(referee_);

    thread_.Create(this, ThreadFunc, "GimbalThread", param.task_stack_depth, param.thread_priority);
    auto lost_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal_LQR* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->SetMode(Mode::SET_MODE_RELAX);
        },
        this);

    auto start_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal_LQR* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->SetMode(Mode::SET_MODE_RELAX);
        },
        this);

    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal_LQR* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          gimbal->SetMode(static_cast<Mode>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_ctrl_callback);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, start_ctrl_callback);
    gimbal_event_.Register(static_cast<uint32_t>(Mode::SET_MODE_RELAX), callback);
    gimbal_event_.Register(static_cast<uint32_t>(Mode::SET_MODE_COMMON), callback);
    gimbal_event_.Register(static_cast<uint32_t>(Mode::SET_MODE_AUTOPATROL),
                           callback);
    gimbal_event_.Register(static_cast<uint32_t>(Mode::SET_MODE_LOW_SENSITIVITY),
                           callback);
  };

  /**
   * @brief 控制线程函数：订阅命令、姿态与角速度，每 1 ms 执行一轮 Update、ParseCMD 与 Control。
   *        Control thread function: subscribes to the command, attitude and angular
   *        velocity Topics and runs Update, ParseCMD and Control every 1 ms.
   *
   * @param gimbal Gimbal_LQR 实例指针。
   *               Pointer to the Gimbal_LQR instance.
   */
  static void ThreadFunc(Gimbal_LQR* gimbal)
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> cmd_suber(gimbal->gimbal_cmd_topic_name_);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        gimbal->euler_topic_name_);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        gimbal->gyro_topic_name_);
    cmd_suber.StartWaiting();
    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    gimbal->last_online_time_ = LibXR::Timebase::GetMicroseconds();

    while (true)
    {
      if (cmd_suber.Available())
      {
        gimbal->cmd_data_ = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }
      if (euler_suber.Available())
      {
        gimbal->euler_ = euler_suber.GetData();
        gimbal->euler_.Pitch() *= -1.0f;
        euler_suber.StartWaiting();
      }
      if (gyro_suber.Available())
      {
        gimbal->gyro_data_ = gyro_suber.GetData();
        gimbal->gyro_data_.y() *= -1.0f;
        gyro_suber.StartWaiting();
      }

      gimbal->Update();
      gimbal->ParseCMD();
      gimbal->Control();
      LibXR::Thread::SleepUntil(last_wake, 1);
    }
  };

  /**
   * @brief 刷新电机反馈与采样间隔，并发布 yaw、pitch 电机相对零点的角度。
   *        Refresh the motor feedback and the sample interval, and publish the yaw and
   *        pitch motor angles relative to their zero points.
   */
  void Update()
  {
    motor_yaw_->Update();
    motor_pit_->Update();
    motor_yaw_feedback_ = motor_yaw_->GetFeedback();
    motor_pit_feedback_ = motor_pit_->GetFeedback();

    auto now = LibXR::Timebase::GetMicroseconds();
    this->dt_ = (now - this->last_online_time_).ToSecondf();
    this->last_online_time_ = now;

    abs_angle_pit_ = motor_pit_feedback_.abs_angle - pit_zero_;
    abs_angle_yaw_ = motor_yaw_feedback_.abs_angle - yaw_zero_;

    topic_yaw_angle_.Publish(abs_angle_yaw_);
    topic_pit_angle_.Publish(abs_angle_pit_);
  }

  /**
   * @brief 按 CMD 控制模式与云台模式解析命令，更新 yaw、pitch 目标及其导数。
   *        Parse the command according to the CMD control mode and the gimbal mode, and
   *        update the yaw and pitch targets and their derivatives.
   */
  void ParseCMD()
  {
    if (cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL)
    {
      if (current_mode_ == Mode::SET_MODE_LOW_SENSITIVITY)
      {
        target_yaw_cmd_ += cmd_data_.yaw * this->dt_ * GIMBAL_MAX_SPEED * 0.1f;
        target_pit_cmd_ += cmd_data_.pit * this->dt_ * GIMBAL_MAX_SPEED * 0.1f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
      }
      else
      {
        target_yaw_cmd_ += cmd_data_.yaw * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
        target_pit_cmd_ += cmd_data_.pit * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
      }
    }
    else
    {
      if (cmd_.GetAIGimbalStatus())
      {
        target_yaw_cmd_ = cmd_data_.yaw;
        target_pit_cmd_ = cmd_data_.pit;
        target_pit_dot_ = cmd_data_.pit_dot;
        target_pit_ddot_ = cmd_data_.pit_ddot;
        target_yaw_dot_ = cmd_data_.yaw_dot;
        target_yaw_ddot_ = cmd_data_.yaw_ddot;
      }
      else
      {
        if (current_mode_ == Mode::SET_MODE_AUTOPATROL)
        {
          target_pit_cmd_ -=
              patrol_range_ * (2 / M_PI) *
              asin(sin(patrol_omega_ *
                       (LibXR::Timebase::GetMilliseconds() - patrol_start_time))) /
              1000.0f;
          target_yaw_cmd_ += 1 * dt_;
        }
        else
        {
          target_yaw_cmd_ -= cmd_data_.yaw * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
          target_pit_cmd_ += cmd_data_.pit * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
          target_pit_dot_ = 0.0f;
          target_pit_ddot_ = 0.0f;
          target_yaw_dot_ = 0.0f;
          target_yaw_ddot_ = 0.0f;
        }
      }
    }
  }

  /**
   * @brief 限制 pitch 目标，计算两轴力矩，并在 yaw 电机正常时叠加 LESO 补偿。
   *        Clamp the pitch target, compute both torque outputs, and add LESO
   *        compensation when the yaw motor is enabled and ready for torque commands.
   */
  void Control()
  {
    this->torque_ = -this->pit_lc_ * sinf(euler_.Pitch() + this->pit_theta_);
    float out_pit = 0.0f;
    float out_yaw = 0.0f;

    PitchLimit(target_pit_cmd_, euler_.Pitch(), motor_pit_feedback_.abs_angle,
               pit_max_angle_, pit_min_angle_, reverse_flag_);
    Solve(out_pit, out_yaw, target_pit_cmd_, target_yaw_cmd_, dt_);

    const bool RELAXED = current_mode_ == Mode::SET_MODE_RELAX;
    if (RELAXED || motor_yaw_feedback_.state != 1)
    {
      yaw_eso_.Reset();
      last_yaw_torque_ = 0.0f;
    }
    else
    {
      // 观测器使用扣除名义库仑摩擦后的上一拍指令力矩。
      // The observer uses the previous torque command with nominal Coulomb friction removed.
      const float NOMINAL_FRICTION = YawCoulombTorque(gyro_data_.z());
      out_yaw += yaw_eso_.Update(euler_.Yaw(), gyro_data_.z(),
                                 last_yaw_torque_ - NOMINAL_FRICTION, j_yaw_, dt_);
      last_yaw_torque_ = out_yaw;
    }

    if (RELAXED)
    {
      motor_yaw_->Relax();
      motor_pit_->Relax();
      return;
    }

    auto motor_control =
        [&](Motor* motor, const Motor::Feedback& fb, const Motor::MotorCmd& cmd)
    {
      if (fb.state == 0)
      {
        motor->Enable();
      }
      else if (fb.state != 0 and fb.state != 1)
      {
        motor->ClearError();
      }
      else
      {
        motor->Control(cmd);
      }
    };

    auto yaw_motor_cmd =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_yaw});
    auto pit_motor_cmd =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_pit});
    motor_control(motor_pit_, motor_pit_feedback_, pit_motor_cmd);
    motor_control(motor_yaw_, motor_yaw_feedback_, yaw_motor_cmd);
  }

  /**
   * @brief 获取云台模式事件对象，激活 Mode 对应的事件 ID 即切换模式。
   *        Get the gimbal mode event object; activating the event ID of a Mode
   *        value switches the mode.
   *
   * @return 云台模式事件对象的引用。
   *         Reference to the gimbal mode event object.
   */
  LibXR::Event& GetEvent() { return gimbal_event_; }

 private:
  /// 云台最大角速度输入 (rad/s)
  /// Maximum angular-velocity input of the gimbal (rad/s)
  static constexpr float GIMBAL_MAX_SPEED = 4.0f * std::numbers::pi_v<float>;

  /**
   * @brief yaw 轴三阶离散 LESO，由 yaw 欧拉角和上一拍力矩指令估计扰动。
   *        Third-order discrete yaw LESO that estimates disturbance from the measured
   *        yaw Euler angle and the previous torque command.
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
     * @param previous_torque 扣除名义库仑摩擦后的上一拍指令力矩 (N·m)。
     *                        Previous torque command minus nominal Coulomb friction (N·m).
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

  CMD& cmd_;
  Gains yaw_lqr_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  Motor* motor_yaw_;
  Motor* motor_pit_;
  float torque_;

  Motor::Feedback motor_yaw_feedback_;
  Motor::Feedback motor_pit_feedback_;

  CMD::GimbalCMD cmd_data_;
  Eigen::Matrix<float, 3, 1> gyro_data_ = Eigen::Matrix<float, 3, 1>::Zero();
  LibXR::EulerAngle<float> euler_;

  LibXR::Event gimbal_event_;
  Mode current_mode_ = Mode::SET_MODE_RELAX;

  LibXR::Topic topic_yaw_angle_ = LibXR::Topic::CreateTopic<float>("yawmotor_angle");
  LibXR::Topic topic_pit_angle_ = LibXR::Topic::CreateTopic<float>("pitchmotor_angle");

  float pit_max_angle_ = 0.0f;
  float pit_min_angle_ = 0.0f;
  float pit_lc_ = 0.0f;
  float pit_theta_ = 0.0f;
  float yaw_k_ = 0.0f;
  float yaw_base_tau_;
  float yaw_base_omega_ = 0.0f;
  YawEso yaw_eso_;
  float yaw_fc_;
  float yaw_fc_smooth_rate_;
  float yaw_fc_error_gain_;
  float last_yaw_torque_ = 0.0f;  ///< 上一拍传给电机驱动的 yaw 力矩指令 (N·m)
  ///< Previous yaw torque command passed to the motor driver (N·m)
  float target_yaw_dot_ = 0.0f;
  float target_yaw_ddot_ = 0.0f;
  float target_pit_dot_ = 0.0f;
  float target_pit_ddot_ = 0.0f;
  float j_pit_ = 0.0f;
  float j_yaw_ = 0.0f;
  LibXR::CycleValue<float> pit_zero_ = 0.0f;
  LibXR::CycleValue<float> yaw_zero_ = 0.0f;
  float patrol_range_ = 0.0f;
  float patrol_omega_ = 0.0f;
  float target_pit_cmd_ = 0.0f;
  LibXR::CycleValue<float> target_yaw_cmd_ = 0.0f;
  float abs_angle_yaw_ = 0.0f;
  float abs_angle_pit_ = 0.0f;
  float last_pit_omega_ = 0.0f;
  float reverse_flag_ = 1.0f;
  LibXR::MillisecondTimestamp patrol_start_time = 0.0f;
  float dt_ = 0.0f;
  LibXR::MicrosecondTimestamp last_online_time_;
  const char* euler_topic_name_;
  const char* gyro_topic_name_;
  const char* gimbal_cmd_topic_name_;
  Referee* referee_;
  LibXR::Thread thread_;

  /**
   * @brief 把 pitch 电机角度上下限换算为欧拉角范围，并限制 pitch 目标；上下限均为 0 时不限位。
   *        Convert the pitch motor angle limits to an Euler angle range and clamp the
   *        pitch target; limiting is disabled when both limits are 0.
   *
   * @param target_pit 目标 pitch 角度 (rad)，被限幅后写回。
   *                   Target pitch angle (rad), clamped in place.
   * @param now_eulr_angle 当前 pitch 欧拉角 (rad)。
   *                       Current pitch Euler angle (rad).
   * @param now_motor_angle 当前 pitch 电机角度 (rad)。
   *                        Current pitch motor angle (rad).
   * @param motor_max 电机角度上限 (rad)。
   *                  Motor angle upper limit (rad).
   * @param motor_min 电机角度下限 (rad)。
   *                  Motor angle lower limit (rad).
   * @param sign 方向符号，电机角与欧拉角同向为 1，反向为 -1。
   *             Direction sign, 1 when the motor angle and the Euler angle have the same
   *             direction, -1 otherwise.
   */
  void PitchLimit(float& target_pit, float now_eulr_angle, float now_motor_angle,
                  float motor_max, float motor_min, float sign)
  {
    if ((motor_max == 0.0f) && (motor_min == 0.0f))
    {
      return;
    };

    LibXR::CycleValue<float> cycle_motor_min(motor_min);
    LibXR::CycleValue<float> cycle_motor_max(motor_max);

    float diff_min = cycle_motor_min - now_motor_angle;
    float diff_max = cycle_motor_max - now_motor_angle;
    float pitch_bound_0 = now_eulr_angle + diff_min / sign;
    float pitch_bound_1 = now_eulr_angle + diff_max / sign;

    float upper_bound = std::max(pitch_bound_0, pitch_bound_1);
    float lower_bound = std::min(pitch_bound_0, pitch_bound_1);
    target_pit = std::clamp(target_pit, lower_bound, upper_bound);
  }

  /**
   * @brief 解算 pitch 串级 PID 和 yaw LQR 的力矩输出，并加入各轴的前馈项。
   *        Compute pitch cascaded PID and yaw LQR torque outputs with their
   *        feedforward terms.
   *
   * @param pit_output pitch 轴输出。
   *                   Pitch axis output.
   * @param yaw_output 叠加 LESO 补偿前的 yaw 轴力矩输出 (N·m)。
   *                   Yaw torque output before LESO compensation (N·m).
   * @param target_pit_angle 目标 pitch 角度 (rad)。
   *                         Target pitch angle (rad).
   * @param target_yaw_angle 目标 yaw 角度 (rad)。
   *                         Target yaw angle (rad).
   * @param dt_ 控制周期 (s)。
   *            Control period (s).
   */
  void Solve(float& pit_output, float& yaw_output, float target_pit_angle,
             const LibXR::CycleValue<float>& target_yaw_angle, float dt_)
  {
    float pit_error = target_pit_angle - euler_.Pitch();
    float target_pit_omega =
        pid_pit_angle_.Calculate(pit_error, 0.0f, dt_) + target_pit_dot_;
    float ff_pit = JFeedforward(target_pit_omega, last_pit_omega_, dt_, j_pit_) +
                   j_pit_ * target_pit_ddot_;
    float gravity_ff_pit = -this->pit_lc_ * sinf(euler_.Pitch() + this->pit_theta_);
    float fb_pit = pid_pit_omega_.Calculate(target_pit_omega, gyro_data_.y(), dt_);
    pit_output = ff_pit + fb_pit + gravity_ff_pit;
    last_pit_omega_ = target_pit_omega;
    const float YAW_ERROR = target_yaw_angle - euler_.Yaw();
    const float YAW_OMEGA_ERROR = target_yaw_dot_ - gyro_data_.z();
    const float YAW_FEEDBACK = yaw_lqr_.CalculateFeedback(YAW_ERROR, YAW_OMEGA_ERROR);
    const float INERTIA_FF = j_yaw_ * target_yaw_ddot_;
    const float FRICTION_RATE = target_yaw_dot_ + yaw_fc_error_gain_ * YAW_ERROR;
    float damping_ff = 0.0f;
    if (yaw_k_ != 0.0f)
    {
      if (yaw_base_tau_ > 0.0f && dt_ > 0.0f && std::isfinite(dt_))
      {
        // ZYX yaw rate assuming small roll, as in NeckGimbal.
        constexpr float MIN_COS_PITCH = 0.2f;
        const float yaw_world = gyro_data_.z() /
                                std::max(std::cos(euler_.Pitch()), MIN_COS_PITCH);
        const float base_rate = yaw_world - motor_yaw_feedback_.omega;
        if (std::isfinite(base_rate))
        {
          yaw_base_omega_ += dt_ / (yaw_base_tau_ + dt_) * (base_rate - yaw_base_omega_);
        }
      }
      damping_ff = yaw_k_ * (FRICTION_RATE - yaw_base_omega_);
    }
    const float FRICTION_FF = YawCoulombTorque(FRICTION_RATE);
    yaw_output = YAW_FEEDBACK + INERTIA_FF + damping_ff + FRICTION_FF;
  }

  /**
   * @brief 按角速度方向计算 tanh 平滑的 yaw 库仑摩擦补偿。
   *        Compute tanh-smoothed yaw Coulomb friction compensation from the
   *        angular-velocity direction.
   *
   * @param rate 用于确定摩擦方向的角速度 (rad/s)。
   *             Angular velocity used to determine the friction direction (rad/s).
   * @return 库仑摩擦补偿力矩 (N·m)。
   *         Coulomb friction compensation torque (N·m).
   */
  float YawCoulombTorque(float rate) const
  {
    if (!(yaw_fc_smooth_rate_ > 0.0f))
    {
      return 0.0f;
    }
    return yaw_fc_ * std::tanh(rate / yaw_fc_smooth_rate_);
  }

  /**
   * @brief 计算转动惯量前馈 J * (target_omega - last_omega) / dt。
   *        Compute the moment-of-inertia feedforward J * (target_omega - last_omega) / dt.
   *
   * @param target_omega 目标角速度 (rad/s)。
   *                     Target angular velocity (rad/s).
   * @param last_omega 上一次的目标角速度 (rad/s)。
   *                   Previous target angular velocity (rad/s).
   * @param dt_ 控制周期 (s)。
   *            Control period (s).
   * @param J 转动惯量 (kg·m^2)。
   *          Moment of inertia (kg·m^2).
   * @return 前馈力矩。
   *         Feedforward torque.
   */
  static float JFeedforward(float target_omega, float last_omega, float dt_, float J)
  {
    float feedforward = 0.0f;
    float delta_omega = target_omega - last_omega;
    feedforward = (J * delta_omega / dt_);
    return feedforward;
  }

  /**
   * @brief 切换云台模式；RELAX 失能电机并清零目标，其他模式以当前姿态为目标并复位 PID。
   *        Switch the gimbal mode; RELAX disables the motors and clears the targets, the
   *        other modes take the current attitude as target and reset the PIDs.
   *
   * @param gimbal_event 目标模式。
   *                     Target mode.
   */
  void SetMode(Mode gimbal_event)
  {
    if (gimbal_event == current_mode_)
    {
      return;
    };
    // SET_MODE_COMMON 与 SET_MODE_LOW_SENSITIVITY 之间切换时保持目标与 PID 状态
    if ((current_mode_ == Mode::SET_MODE_COMMON &&
         gimbal_event == Mode::SET_MODE_LOW_SENSITIVITY) ||
        (current_mode_ == Mode::SET_MODE_LOW_SENSITIVITY &&
         gimbal_event == Mode::SET_MODE_COMMON))
    {
      current_mode_ = gimbal_event;
      return;
    }
    current_mode_ = gimbal_event;

    switch (gimbal_event)
    {
      case Mode::SET_MODE_RELAX:
        motor_yaw_->Disable();
        motor_pit_->Disable();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        target_pit_cmd_ = 0.0f;
        target_yaw_cmd_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case Mode::SET_MODE_COMMON:
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        last_pit_omega_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case Mode::SET_MODE_AUTOPATROL:
        patrol_start_time = LibXR::Timebase::GetMilliseconds();
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        last_pit_omega_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case Mode::SET_MODE_LOW_SENSITIVITY:
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        last_pit_omega_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      default:
        break;
    }
  }
};

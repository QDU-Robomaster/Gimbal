#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 云台控制模块：pitch / yaw 两轴的角度环与角速度环闭环控制 / Gimbal control Module with cascaded angle and angular-velocity loops on the pitch and yaw axes
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "CMD.hpp"
#include "EISMC.hpp"
#include "Motor.hpp"
#include "YawEso.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

#include "GimbalEvent.hpp"
#include "GimbalMbcIdentification.hpp"

class Referee;

/**
 * @brief 云台控制模块：pitch / yaw 两轴的角度环与角速度环闭环控制。
 *        Gimbal control Module with cascaded angle and angular-velocity loops on the
 *        pitch and yaw axes.
 */
class Gimbal
{
 public:
  enum class YawAlgorithm { PID, LQR, EISMC };

  /// Ozone: relative IMU yaw turn in degrees [-180, 180] while in RELAX; 999 disables.
  volatile float manual_yaw_delta_deg_ = MANUAL_YAW_DISABLED_DEG;

  struct YawControl
  {
    struct PID
    {
      LibXR::PID<float>::Param angle;
      LibXR::PID<float>::Param omega;
    };

    struct LQR
    {
      struct Eso
      {
        float bandwidth;
        float comp_gain;
        float comp_limit;
      };

      float k_theta;
      float k_omega;
      Eso eso;
    };

    struct SMC
    {
      float K;
      float c1;
      float c2;
      float eta;
      float phi;
      float pos_eps;
      float integral_limit;
      float output_limit;
    };

    YawAlgorithm algorithm;
    PID pid;
    LQR lqr;
    SMC smc;
    float friction_error_gain;  ///< LQR、EISMC 将 yaw 误差换为摩擦补偿参考速度的系数 (1/s)
  };

  struct RemotePitch
  {
    float max_speed;
    float damping;
    float coulomb;
    float friction_smoothing;
  };

  /**
   * @brief 云台配置参数。
   *        Gimbal configuration parameters.
   */
  struct Param
  {
    uint32_t task_stack_depth;  ///< 线程栈深
    ///< Thread stack depth
    LibXR::PID<float>::Param pid_yaw_angle;  ///< yaw 角度环 PID（旧配置入口）
    ///< Yaw angle-loop PID
    LibXR::PID<float>::Param pid_yaw_omega;  ///< yaw 角速度环 PID（旧配置入口）
    ///< Yaw angular-velocity-loop PID
    LibXR::PID<float>::Param pid_pit_angle;  ///< pitch 角度环 PID
    ///< Pitch angle-loop PID
    LibXR::PID<float>::Param pid_pit_omega;  ///< pitch 角速度环 PID
    ///< Pitch angular-velocity-loop PID
    float pit_max_angle;  ///< pitch 电机角度上限 (rad)，上下限均为 0 时不限位
    ///< Pitch motor angle upper limit (rad); limiting is disabled when both limits are 0
    float pit_min_angle;  ///< pitch 电机角度下限 (rad)
    ///< Pitch motor angle lower limit (rad)
    float pit_lc;  ///< pitch 质心距离 (m，水平向上为正) 乘以质心重力 (N)
    ///< Pitch center-of-mass distance (m, positive upward from the horizontal) times its
    ///< weight (N)
    float pit_theta;  ///< pitch 质心与重力轴线夹角 (rad)
    ///< Angle between the pitch center of mass and the gravity axis (rad)
    float yaw_k;  ///< yaw 阻尼系数，乘以 yaw 电机角速度
    ///< Yaw damping coefficient, multiplies the yaw motor angular velocity
    float j_pit;  ///< pitch 转动惯量 (kg·m^2)
    ///< Pitch moment of inertia (kg·m^2)
    float j_yaw;  ///< yaw 转动惯量 (kg·m^2)
    ///< Yaw moment of inertia (kg·m^2)
    float pit_zero;  ///< pitch 电机零点 (rad)
    ///< Pitch motor zero point (rad)
    float yaw_zero;  ///< yaw 电机零点 (rad)
    ///< Yaw motor zero point (rad)
    float patrol_range;  ///< 自动巡逻的 pitch 摆动幅度
    ///< Pitch oscillation amplitude of the automatic patrol
    float patrol_omega;  ///< 自动巡逻的角频率，时间以 ms 计 (rad/ms)
    ///< Angular frequency of the automatic patrol, time in ms (rad/ms)
    bool reverse_flag;  ///< pitch 电机角与欧拉角同向为 true
    ///< True when the pitch motor angle and the Euler angle have the same direction
    LibXR::Thread::Priority thread_priority;  ///< 线程优先级
    ///< Thread priority
    const char* euler_topic_name;  ///< 订阅的云台姿态欧拉角 Topic 名称
    ///< Name of the subscribed gimbal Euler angle Topic
    const char* gyro_topic_name;  ///< 订阅的云台角速度 Topic 名称
    ///< Name of the subscribed gimbal angular velocity Topic
    const char* gimbal_cmd_topic_name;  ///< 订阅的云台控制命令 Topic 名称
    ///< Name of the subscribed gimbal command Topic
    float yaw_fc;  ///< yaw 库仑摩擦补偿幅值 (N·m)
    ///< Yaw Coulomb friction compensation magnitude (N·m)
    float yaw_fc_smooth_rate;  ///< 摩擦补偿的平滑速度尺度 (rad/s)，正值启用
    ///< Friction smoothing speed scale (rad/s); positive to enable
  };

  /**
   * @brief 构造 Gimbal，创建控制线程并注册模式事件。
   *        Construct Gimbal, create the control thread and register the mode events.
   *
   * @param cmd 命令模块实例。
   *            Command Module instance.
   * @param motor_pit pitch 轴电机。
   *                  Pitch axis motor.
   * @param motor_yaw yaw 轴电机。
   *                  Yaw axis motor.
   * @param referee Referee 实例指针。
   *                Pointer to a Referee instance.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  Gimbal(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
         const Param& param = {.task_stack_depth = 2048,
                               .pid_yaw_angle = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = true},
                               .pid_yaw_omega = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = true},
                               .pid_pit_angle = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = false},
                               .pid_pit_omega = {.k = 0.0f,
                                                 .p = 0.0f,
                                                 .i = 0.0f,
                                                 .d = 0.0f,
                                                 .i_limit = 0.0f,
                                                 .out_limit = 0.0f,
                                                 .cycle = false},
                               .pit_max_angle = 0.0f,
                               .pit_min_angle = 0.0f,
                               .pit_lc = 0.0f,
                               .pit_theta = 0.0f,
                               .yaw_k = 0.0f,
                               .j_pit = 0.0f,
                               .j_yaw = 0.0f,
                               .pit_zero = 0.0f,
                               .yaw_zero = 0.0f,
                               .patrol_range = 0.0f,
                               .patrol_omega = 0.0f,
                               .reverse_flag = false,
                               .thread_priority = LibXR::Thread::Priority::MEDIUM,
                               .euler_topic_name = "ahrs_euler",
                               .gyro_topic_name = "bmi088_gyro",
                               .gimbal_cmd_topic_name = "gimbal_cmd",
                               .yaw_fc = 0.0f,
                               .yaw_fc_smooth_rate = 0.0f})
      : Gimbal(cmd, motor_pit, motor_yaw, referee, param,
               {.algorithm = YawAlgorithm::PID,
                .pid = {param.pid_yaw_angle, param.pid_yaw_omega},
                .lqr = {}, .smc = {}, .friction_error_gain = 0.0f})
  {
  }

  Gimbal(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
         const Param& param, const YawControl& yaw, bool hold_pitch_zero_in_common = false,
         float rc_yaw_accel_limit = 0.0f, GimbalMbcIdentification* mbc_ident = nullptr)
      : Gimbal(cmd, motor_pit, motor_yaw, referee, param, yaw, hold_pitch_zero_in_common,
               rc_yaw_accel_limit, mbc_ident, {})
  {
  }

  Gimbal(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
         const Param& param, const YawControl& yaw, const RemotePitch& rc_pitch)
      : Gimbal(cmd, motor_pit, motor_yaw, referee, param, yaw, false, 0.0f, nullptr, rc_pitch)
  {
  }

  Gimbal(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
         const Param& param, const YawControl& yaw, bool hold_pitch_zero_in_common,
         float rc_yaw_accel_limit, GimbalMbcIdentification* mbc_ident, const RemotePitch& rc_pitch)
      : mbc_ident_(mbc_ident),
        cmd_(cmd),
        yaw_algorithm_(yaw.algorithm),
        yaw_lqr_(yaw.lqr),
        yaw_eso_({yaw.lqr.eso.bandwidth, yaw.lqr.eso.comp_gain, yaw.lqr.eso.comp_limit}),
        yaw_eismc_({.J = param.j_yaw,
                    .K = yaw.smc.K,
                    .c1 = yaw.smc.c1,
                    .c2 = yaw.smc.c2,
                    .eta = yaw.smc.eta,
                    .phi = yaw.smc.phi,
                    .pos_eps = yaw.smc.pos_eps,
                    .integral_limit = yaw.smc.integral_limit,
                    .output_limit = yaw.smc.output_limit}),
        pid_yaw_angle_(yaw.pid.angle),
        pid_yaw_omega_(yaw.pid.omega),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        motor_yaw_(&motor_yaw),
        motor_pit_(&motor_pit),
        pit_max_angle_(param.pit_max_angle),
        pit_min_angle_(param.pit_min_angle),
        pit_lc_(param.pit_lc),
        pit_theta_(param.pit_theta),
        yaw_k_(param.yaw_k),
        yaw_fc_(param.yaw_fc),
        yaw_fc_smooth_rate_(param.yaw_fc_smooth_rate),
        yaw_fc_error_gain_(yaw.friction_error_gain),
        j_pit_(param.j_pit),
        j_yaw_(param.j_yaw),
        pit_zero_(param.pit_zero),
        yaw_zero_(param.yaw_zero),
        patrol_range_(param.patrol_range),
        patrol_omega_(param.patrol_omega),
        reverse_flag_(param.reverse_flag ? 1.0f : -1.0f),
        hold_pitch_zero_in_common_(hold_pitch_zero_in_common),
        rc_yaw_accel_limit_(rc_yaw_accel_limit),
        rc_pitch_(rc_pitch),
        euler_topic_name_(param.euler_topic_name),
        gyro_topic_name_(param.gyro_topic_name),
        gimbal_cmd_topic_name_(param.gimbal_cmd_topic_name),
        referee_(referee)
  {
    UNUSED(referee_);

    thread_.Create(this, ThreadFunc, "GimbalThread", param.task_stack_depth, param.thread_priority);
    auto lost_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->SetMode(GimbalEvent::SET_MODE_RELAX);
        },
        this);

    auto start_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->SetMode(GimbalEvent::SET_MODE_COMMON);
        },
        this);

    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id)
        {
          UNUSED(in_isr);
          gimbal->SetMode(static_cast<GimbalEvent>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_ctrl_callback);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, start_ctrl_callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_RELAX), callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_COMMON), callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_AUTOPATROL),
                           callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_LOW_SENSITIVITY),
                           callback);
  };

  /**
   * @brief 控制线程函数：订阅命令、姿态与角速度，每 1 ms 执行一轮 Update、ParseCMD 与 Control。
   *        Control thread function: subscribes to the command, attitude and angular
   *        velocity Topics and runs Update, ParseCMD and Control every 1 ms.
   *
   * @param gimbal Gimbal 实例指针。
   *               Pointer to the Gimbal instance.
   */
  static void ThreadFunc(Gimbal* gimbal)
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
      {
        LibXR::Mutex::LockGuard lock(gimbal->control_mutex_);
        const bool cmd_updated = cmd_suber.Available();
        if (cmd_updated)
        {
          gimbal->cmd_data_ = cmd_suber.GetData();
          cmd_suber.StartWaiting();
        }
        if (euler_suber.Available())
        {
          gimbal->euler_ = euler_suber.GetData();
          gimbal->last_euler_us_ = LibXR::Timebase::GetMicroseconds();
          euler_suber.StartWaiting();
        }
        if (gyro_suber.Available())
        {
          gimbal->gyro_data_ = gyro_suber.GetData();
          gimbal->last_gyro_us_ = LibXR::Timebase::GetMicroseconds();
          gyro_suber.StartWaiting();
        }

        gimbal->Update();
        const bool mbc_target = gimbal->mbc_ident_ && gimbal->UpdateMbcTargets();
        const bool yaw_only = gimbal->UpdateManualYawTarget();
        if (!yaw_only && !mbc_target)
          gimbal->ParseCMD(cmd_updated);
        gimbal->Control(yaw_only);
      }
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
    if (!yaw_identifying_)
    {
      motor_yaw_->Update();
      motor_yaw_feedback_ = motor_yaw_->GetFeedback();
    }
    motor_pit_->Update();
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
  void ParseCMD(bool cmd_updated = false)
  {
    // 上位机目标是绝对角度，不受 CMD 当前模式影响。
    // Upper-computer targets are absolute angles regardless of the CMD mode.
    if (cmd_.GetAIGimbalStatus())
    {
      target_yaw_cmd_ = cmd_data_.yaw;
      target_pit_cmd_ = cmd_data_.pit;
      target_pit_dot_ = cmd_data_.pit_dot;
      target_pit_ddot_ = cmd_data_.pit_ddot;
      target_yaw_dot_ = cmd_data_.yaw_dot;
      target_yaw_ddot_ = cmd_data_.yaw_ddot;
      return;
    }

    if (cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL)
    {
      if (!(dt_ > 0.0f))
      {
        target_yaw_ddot_ = 0.0f;
        return;
      }

      const float sensitivity =
          current_mode_ == GimbalEvent::SET_MODE_LOW_SENSITIVITY ? 0.1f : 1.0f;
      if (rc_pitch_.max_speed > 0.0f)
      {
        if (current_mode_ == GimbalEvent::SET_MODE_RELAX) return;
        UpdateRemoteRates(cmd_updated, sensitivity);
        target_yaw_cmd_ += target_yaw_dot_ * dt_;
        target_pit_cmd_ += target_pit_dot_ * dt_;
        return;
      }
      float yaw_rate = cmd_data_.yaw * GIMBAL_MAX_SPEED * sensitivity;
      if (yaw_algorithm_ != YawAlgorithm::PID && rc_yaw_accel_limit_ > 0.0f)
      {
        const float last_yaw_rate = target_yaw_dot_;
        const float max_delta = rc_yaw_accel_limit_ * dt_;
        yaw_rate = std::clamp(yaw_rate, last_yaw_rate - max_delta, last_yaw_rate + max_delta);
        target_yaw_dot_ = yaw_rate;
        target_yaw_ddot_ = ReferenceAcceleration(yaw_rate, last_yaw_rate, dt_);
      }
      else
      {
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
      }
      target_yaw_cmd_ += yaw_rate * dt_;
      target_pit_cmd_ += cmd_data_.pit * GIMBAL_MAX_SPEED * sensitivity * dt_;
      target_pit_dot_ = 0.0f;
      target_pit_ddot_ = 0.0f;
    }
    else
    {
      if (current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL)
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

  /**
   * @brief 限制 pitch 目标并计算两轴输出；RELAX 模式下电机 Relax，其他模式按电机状态使能、清错或以力矩模式下发。
   *        Clamp the pitch target and compute both axis outputs; in RELAX mode the motors
   *        are relaxed, otherwise they are enabled, cleared of errors or sent torque
   *        commands depending on their state.
   */
  void Control(bool yaw_only = false)
  {
    this->torque_ = -this->pit_lc_ * sinf(euler_.Pitch() + this->pit_theta_);
    float out_pit = 0.0f;
    float out_yaw = 0.0f;

    float target_pit = target_pit_cmd_;
    bool pitch_limited = false;
    if (!yaw_only)
    {
      const bool hold_pitch = hold_pitch_zero_in_common_ &&
                              current_mode_ == GimbalEvent::SET_MODE_COMMON;
      if (hold_pitch)
      {
        target_pit_cmd_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        target_pit = 0.0f;
      }
      PitchLimit(target_pit, euler_.Pitch(), motor_pit_feedback_.abs_angle,
                 pit_max_angle_, pit_min_angle_, reverse_flag_);
      pitch_limited = target_pit != target_pit_cmd_;
      if (!hold_pitch) target_pit_cmd_ = target_pit;
    }
    Solve(out_pit, out_yaw, target_pit, target_yaw_cmd_, dt_, pitch_limited, yaw_only);

    if (yaw_algorithm_ == YawAlgorithm::LQR && yaw_lqr_.eso.bandwidth > 0.0f)
    {
      if ((!yaw_only && current_mode_ == GimbalEvent::SET_MODE_RELAX) || yaw_identifying_ ||
          motor_yaw_feedback_.state != 1)
      {
        yaw_eso_.Reset();
      }
      else
      {
        // Use the motor's reported torque so driver clipping is reflected in the input.
        const float omega = motor_yaw_feedback_.omega;
        const float nominal_load = yaw_k_ * omega + YawCoulombTorque(omega);
        out_yaw += yaw_eso_.Update(euler_.Yaw(), gyro_data_.z(),
                                  motor_yaw_feedback_.torque - nominal_load, j_yaw_, dt_);
      }
    }

    auto yaw_motor_cmd =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_yaw});
    auto pit_motor_cmd =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE, .torque = out_pit});

    if (!yaw_only && current_mode_ == GimbalEvent::SET_MODE_RELAX)
    {
      if (!yaw_identifying_) motor_yaw_->Relax();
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

    if (yaw_only)
      motor_pit_->Relax();
    else
      motor_control(motor_pit_, motor_pit_feedback_, pit_motor_cmd);
    if (!yaw_identifying_)
      motor_control(motor_yaw_, motor_yaw_feedback_, yaw_motor_cmd);

    if (!yaw_only && mbc_ident_ && motor_pit_feedback_.state == 1 &&
        motor_yaw_feedback_.state == 1 &&
        !yaw_identifying_)
    {
      mbc_sample_.u_pit = out_pit;
      mbc_sample_.u_yaw = out_yaw;
      mbc_ident_->Record(mbc_sample_);
    }
  }

  /**
   * @brief 获取云台模式事件对象，激活 GimbalEvent 对应的事件 ID 即切换模式。
   *        Get the gimbal mode event object; activating the event ID of a GimbalEvent
   *        value switches the mode.
   *
   * @return 云台模式事件对象的引用。
   *         Reference to the gimbal mode event object.
   */
  LibXR::Event& GetEvent() { return gimbal_event_; }

  /**
   * @brief 供独立辨识模块借用 yaw 电机，切换时等待当前控制轮结束。
   *        Let an independent identifier borrow the yaw motor between control cycles.
   *
   * @return true 暂停 yaw 电机读写，false 恢复并以当前姿态重置 yaw 目标。
   *         Callback accepting true to yield, false to resume at the current attitude.
   */
  LibXR::Callback<bool> GetYawIdentificationControl()
  {
    return LibXR::Callback<bool>::Create(
        [](bool, Gimbal* gimbal, bool identifying)
        {
          LibXR::Mutex::LockGuard lock(gimbal->control_mutex_);
          gimbal->yaw_identifying_ = identifying;
          if (identifying) gimbal->manual_yaw_delta_deg_ = MANUAL_YAW_DISABLED_DEG;
          gimbal->target_yaw_cmd_ = gimbal->euler_.Yaw();
          gimbal->target_yaw_dot_ = 0.0f;
          gimbal->target_yaw_ddot_ = 0.0f;
          gimbal->last_rc_sample_us_ = 0;
          gimbal->last_yaw_omega_ = 0.0f;
          gimbal->ResetYawController();
        },
        this);
  }

 private:
  LibXR::Mutex control_mutex_;
  bool yaw_identifying_ = false;
  static constexpr float MANUAL_YAW_DISABLED_DEG = 999.0f;
  bool manual_yaw_active_ = false;
  float applied_yaw_delta_deg_ = MANUAL_YAW_DISABLED_DEG;
  LibXR::CycleValue<float> manual_yaw_target_ = 0.0f;
  GimbalMbcIdentification* const mbc_ident_;
  GimbalMbcIdentification::Sample mbc_sample_{};
  uint64_t last_euler_us_ = 0;
  uint64_t last_gyro_us_ = 0;
  CMD& cmd_;
  YawAlgorithm yaw_algorithm_;
  YawControl::LQR yaw_lqr_;
  YawEso yaw_eso_;
  EISMC yaw_eismc_;
  LibXR::PID<float> pid_yaw_angle_;
  LibXR::PID<float> pid_yaw_omega_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  Motor* motor_yaw_;
  Motor* motor_pit_;
  float torque_;

  Motor::Feedback motor_yaw_feedback_;
  Motor::Feedback motor_pit_feedback_;

  CMD::GimbalCMD cmd_data_;
  Eigen::Matrix<float, 3, 1> gyro_data_;
  LibXR::EulerAngle<float> euler_;

  LibXR::Event gimbal_event_;
  GimbalEvent current_mode_ = GimbalEvent::SET_MODE_RELAX;

  LibXR::Topic topic_yaw_angle_ = LibXR::Topic::CreateTopic<float>("yawmotor_angle");
  LibXR::Topic topic_pit_angle_ = LibXR::Topic::CreateTopic<float>("pitchmotor_angle");

  float pit_max_angle_ = 0.0f;
  float pit_min_angle_ = 0.0f;
  float pit_lc_ = 0.0f;
  float pit_theta_ = 0.0f;
  float yaw_k_ = 0.0f;
  float yaw_fc_ = 0.0f;
  float yaw_fc_smooth_rate_ = 0.0f;
  float yaw_fc_error_gain_ = 0.0f;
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
  float last_yaw_omega_ = 0.0f;
  float reverse_flag_ = 1.0f;
  const bool hold_pitch_zero_in_common_;
  const float rc_yaw_accel_limit_;
  const RemotePitch rc_pitch_;
  uint64_t last_rc_sample_us_ = 0;
  uint64_t rc_sample_period_us_ = 0;
  LibXR::MillisecondTimestamp patrol_start_time = 0.0f;
  float dt_ = 0.0f;
  LibXR::MicrosecondTimestamp last_online_time_;
  const char* euler_topic_name_;
  const char* gyro_topic_name_;
  const char* gimbal_cmd_topic_name_;
  Referee* referee_;
  LibXR::Thread thread_;

  void UpdateRemoteRates(bool cmd_updated, float sensitivity)
  {
    const uint64_t now = last_online_time_;
    if (cmd_updated)
    {
      const float yaw_rate = cmd_data_.yaw * GIMBAL_MAX_SPEED * sensitivity;
      const float pitch_rate = cmd_data_.pit * rc_pitch_.max_speed * sensitivity;
      rc_sample_period_us_ = last_rc_sample_us_ ? now - last_rc_sample_us_ : 0;
      if (rc_sample_period_us_ != 0)
      {
        const float period = rc_sample_period_us_ * 1e-6f;
        target_yaw_ddot_ = ReferenceAcceleration(yaw_rate, target_yaw_dot_, period);
        target_pit_ddot_ = ReferenceAcceleration(pitch_rate, target_pit_dot_, period);
      }
      else
      {
        target_yaw_ddot_ = target_pit_ddot_ = 0.0f;
      }
      target_yaw_dot_ = yaw_rate;
      target_pit_dot_ = pitch_rate;
      last_rc_sample_us_ = now;
    }
    else if (now - last_rc_sample_us_ >= rc_sample_period_us_)
    {
      target_yaw_ddot_ = target_pit_ddot_ = 0.0f;
    }
  }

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

  bool ImuSamplesFresh(uint64_t now) const
  {
    return last_euler_us_ && last_gyro_us_ &&
           now - last_euler_us_ < 50000 && now - last_gyro_us_ < 20000;
  }

  bool UpdateManualYawTarget()
  {
    const float delta_deg = manual_yaw_delta_deg_;
    const bool requested = current_mode_ == GimbalEvent::SET_MODE_RELAX && !yaw_identifying_ &&
                           delta_deg >= -180.0f && delta_deg <= 180.0f;
    if (!requested) applied_yaw_delta_deg_ = MANUAL_YAW_DISABLED_DEG;

    const bool active = requested && ImuSamplesFresh(last_online_time_) &&
                        std::isfinite(euler_.Yaw()) &&
                        std::isfinite(euler_.Pitch()) && std::isfinite(euler_.Roll()) &&
                        gyro_data_.allFinite() && motor_yaw_feedback_.temp < 70.0f &&
                        std::isfinite(motor_yaw_feedback_.omega) && dt_ > 0.0f && dt_ <= 0.02f;
    if (manual_yaw_active_ != active)
    {
      ResetYawController();
      last_yaw_omega_ = 0.0f;
      manual_yaw_active_ = active;
    }
    if (active)
    {
      if (delta_deg != applied_yaw_delta_deg_)
      {
        const float delta_rad = delta_deg * (static_cast<float>(LibXR::TWO_PI) / 360.0f);
        manual_yaw_target_ = euler_.Yaw() + delta_rad;
        applied_yaw_delta_deg_ = delta_deg;
      }
      target_yaw_cmd_ = manual_yaw_target_;
      target_yaw_dot_ = 0.0f;
      target_yaw_ddot_ = 0.0f;
    }
    return active;
  }

  bool UpdateMbcTargets()
  {
    const uint64_t now = LibXR::Timebase::GetMicroseconds();
    const float pit = euler_.Pitch();
    const float yaw = euler_.Yaw();
    const float roll = euler_.Roll();
    const float cos_pit = std::cos(pit);
    const float cos_roll = std::cos(roll);
    const float sin_roll = std::sin(roll);
    const bool valid_pose = std::abs(cos_pit) > 0.5f && std::isfinite(yaw) &&
                            std::isfinite(roll) && gyro_data_.allFinite();
    if (valid_pose)
    {
      // Convert body-axis gyro data to derivatives of the recorded ZYX angles.
      mbc_sample_ = {static_cast<uint32_t>(now), pit, yaw,
                     cos_roll * gyro_data_.y() - sin_roll * gyro_data_.z(),
                     (sin_roll * gyro_data_.y() + cos_roll * gyro_data_.z()) / cos_pit,
                     0.0f, 0.0f};
    }
    const bool ready = valid_pose && ImuSamplesFresh(now) &&
                       dt_ > 0.0f && dt_ <= 0.02f && !yaw_identifying_ &&
                       motor_pit_feedback_.state == 1 && motor_yaw_feedback_.state == 1 &&
                       motor_pit_feedback_.temp < 70.0f && motor_yaw_feedback_.temp < 70.0f;
    float pitch_lo = -3.14159265f;
    float pitch_hi = 3.14159265f;
    PitchLimit(pitch_lo, pit, motor_pit_feedback_.position,
               pit_max_angle_, pit_min_angle_, reverse_flag_);
    PitchLimit(pitch_hi, pit, motor_pit_feedback_.position,
               pit_max_angle_, pit_min_angle_, reverse_flag_);
    float pitch_target = target_pit_cmd_;
    float yaw_target = target_yaw_cmd_;
    if (!mbc_ident_->Update(current_mode_ == GimbalEvent::SET_MODE_COMMON, ready, dt_,
                            mbc_sample_, pitch_lo, pitch_hi, pitch_target, yaw_target))
      return false;
    target_pit_cmd_ = pitch_target;
    target_yaw_cmd_ = yaw_target;
    target_pit_dot_ = mbc_ident_->GetPitchReferenceVelocity();
    target_pit_ddot_ = 0.0f;
    target_yaw_dot_ = target_yaw_ddot_ = 0.0f;
    return true;
  }

  /**
   * @brief 解算两轴的力矩输出：角度环、角速度环、转动惯量前馈与补偿项。
   *        Solve the torque outputs of both axes: angle loop, angular-velocity loop,
   *        moment-of-inertia feedforward and compensation terms.
   *
   * @param pit_output pitch 轴输出。
   *                   Pitch axis output.
   * @param yaw_output yaw 轴输出。
   *                   Yaw axis output.
   * @param target_pit_angle 目标 pitch 角度 (rad)。
   *                         Target pitch angle (rad).
   * @param target_yaw_angle 目标 yaw 角度 (rad)。
   *                         Target yaw angle (rad).
   * @param dt_ 控制周期 (s)。
   *            Control period (s).
   */
  void Solve(float& pit_output, float& yaw_output, float target_pit_angle,
             const LibXR::CycleValue<float>& target_yaw_angle, float dt_,
             bool pitch_limited = false, bool yaw_only = false)
  {
    const bool remote_pitch = rc_pitch_.max_speed > 0.0f;
    float pit_omega = gyro_data_.y();
    float yaw_omega = gyro_data_.z();
    const float cos_pit = std::cos(euler_.Pitch());
    if (remote_pitch && std::abs(cos_pit) > 0.5f)
    {
      const float cos_roll = std::cos(euler_.Roll());
      const float sin_roll = std::sin(euler_.Roll());
      pit_omega = cos_roll * gyro_data_.y() - sin_roll * gyro_data_.z();
      yaw_omega = (sin_roll * gyro_data_.y() + cos_roll * gyro_data_.z()) / cos_pit;
    }

    if (!yaw_only)
    {
      float pit_error = target_pit_angle - euler_.Pitch();
      const float pit_ref_rate = remote_pitch && pitch_limited ? 0.0f : target_pit_dot_;
      float target_pit_omega =
          pid_pit_angle_.Calculate(pit_error, 0.0f, dt_) + pit_ref_rate;
      const float pit_ref_accel = remote_pitch && pitch_limited ? 0.0f : target_pit_ddot_;
      float ff_pit = j_pit_ * pit_ref_accel;
      if (remote_pitch)
      {
        ff_pit += rc_pitch_.damping * motor_pit_feedback_.omega +
                  CoulombTorque(target_pit_omega, rc_pitch_.coulomb, rc_pitch_.friction_smoothing);
      }
      else
      {
        ff_pit += JFeedforward(target_pit_omega, last_pit_omega_, dt_, j_pit_);
      }
      float gravity_ff_pit = -this->pit_lc_ * sinf(euler_.Pitch() + this->pit_theta_);
      float fb_pit = pid_pit_omega_.Calculate(target_pit_omega, pit_omega, dt_);
      pit_output = ff_pit + fb_pit + gravity_ff_pit;
      last_pit_omega_ = target_pit_omega;
    }
    if (yaw_identifying_)
    {
      yaw_output = 0.0f;
      return;
    }
    const float yaw_error = target_yaw_angle - euler_.Yaw();
    float friction_rate = target_yaw_dot_ + yaw_fc_error_gain_ * yaw_error;
    float ff_yaw = j_yaw_ * target_yaw_ddot_;
    float fb_yaw = 0.0f;
    switch (yaw_algorithm_)
    {
      case YawAlgorithm::PID:
      {
        const float target_yaw_omega =
            pid_yaw_angle_.Calculate(yaw_error, 0.0f, dt_) + target_yaw_dot_;
        ff_yaw += JFeedforward(target_yaw_omega, last_yaw_omega_, dt_, j_yaw_);
        fb_yaw = pid_yaw_omega_.Calculate(target_yaw_omega, yaw_omega, dt_);
        friction_rate = target_yaw_omega;
        last_yaw_omega_ = target_yaw_omega;
        break;
      }
      case YawAlgorithm::LQR:
        fb_yaw = yaw_lqr_.k_theta * yaw_error +
                 yaw_lqr_.k_omega * (target_yaw_dot_ - yaw_omega);
        break;
      case YawAlgorithm::EISMC:
        // The shared feedforward already handles target_yaw_ddot_.
        fb_yaw = yaw_eismc_.Calculate(yaw_error, 0.0f, yaw_omega, target_yaw_dot_, 0.0f, dt_);
        break;
    }
    const float damping_ff_yaw = yaw_k_ * motor_yaw_feedback_.omega;
    const float friction_ff_yaw = YawCoulombTorque(friction_rate);
    yaw_output = ff_yaw + fb_yaw + damping_ff_yaw + friction_ff_yaw;
  }

  float YawCoulombTorque(float rate) const
  {
    return CoulombTorque(rate, yaw_fc_, yaw_fc_smooth_rate_);
  }

  static float CoulombTorque(float rate, float fc, float smooth_rate)
  {
    return smooth_rate > 0.0f ? fc * std::tanh(rate / smooth_rate) : 0.0f;
  }

  void ResetYawController()
  {
    pid_yaw_angle_.Reset();
    pid_yaw_omega_.Reset();
    yaw_eismc_.Reset();
    yaw_eso_.Reset();
  }

  static float ReferenceAcceleration(float target_omega, float last_omega, float dt)
  {
    return (target_omega - last_omega) / dt;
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
    return J * ReferenceAcceleration(target_omega, last_omega, dt_);
  }

  /**
   * @brief 切换云台模式；RELAX 失能电机并清零目标，其他模式以当前姿态为目标并复位 PID。
   *        Switch the gimbal mode; RELAX disables the motors and clears the targets, the
   *        other modes take the current attitude as target and reset the PIDs.
   *
   * @param gimbal_event 目标模式。
   *                     Target mode.
   */
  void SetMode(GimbalEvent gimbal_event)
  {
    LibXR::Mutex::LockGuard lock(control_mutex_);
    if (gimbal_event == current_mode_)
    {
      return;
    };
    // SET_MODE_COMMON 与 SET_MODE_LOW_SENSITIVITY 之间切换时保持目标与 PID 状态
    if ((current_mode_ == GimbalEvent::SET_MODE_COMMON &&
         gimbal_event == GimbalEvent::SET_MODE_LOW_SENSITIVITY) ||
        (current_mode_ == GimbalEvent::SET_MODE_LOW_SENSITIVITY &&
         gimbal_event == GimbalEvent::SET_MODE_COMMON))
    {
      current_mode_ = gimbal_event;
      return;
    }
    current_mode_ = gimbal_event;
    manual_yaw_delta_deg_ = MANUAL_YAW_DISABLED_DEG;
    last_rc_sample_us_ = 0;

    switch (gimbal_event)
    {
      case GimbalEvent::SET_MODE_RELAX:
        if (!yaw_identifying_) motor_yaw_->Disable();
        motor_pit_->Disable();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        ResetYawController();
        target_pit_cmd_ = 0.0f;
        target_yaw_cmd_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case GimbalEvent::SET_MODE_COMMON:
        target_pit_cmd_ = hold_pitch_zero_in_common_ ? 0.0f : euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        ResetYawController();
        last_pit_omega_ = 0.0f;
        last_yaw_omega_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case GimbalEvent::SET_MODE_AUTOPATROL:
        patrol_start_time = LibXR::Timebase::GetMilliseconds();
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        ResetYawController();
        last_pit_omega_ = 0.0f;
        last_yaw_omega_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;
      case GimbalEvent::SET_MODE_LOW_SENSITIVITY:
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        pid_pit_angle_.Reset();
        pid_pit_omega_.Reset();
        ResetYawController();
        last_pit_omega_ = 0.0f;
        last_yaw_omega_ = 0.0f;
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

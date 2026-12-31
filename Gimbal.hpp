#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 云台控制模块：pitch / yaw 两轴的角度环与角速度环闭环控制 / Gimbal control Module with cascaded angle and angular-velocity loops on the pitch and yaw axes
depends:
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/Motor
  ref: same-or-dev
- id: QDU-Robomaster/Referee
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "CMD.hpp"
#include "Motor.hpp"
#include "Referee.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

#define UI_GIMBAL_LAYER 3

static constexpr float GIMBAL_MAX_SPEED = M_PI * 4.0f;
static constexpr float FOLD_TARGET_ANGLE = 1.25f;      ///< 折叠目标位置 (rad)
static constexpr float UNFOLD_TARGET_ANGLE = 2.316f;   ///< 展开目标位置 (rad)
static constexpr float FOLD_STROKE =
    UNFOLD_TARGET_ANGLE - FOLD_TARGET_ANGLE;           ///< 折叠行程 (rad)
static constexpr float FOLD_PIT_STOW_ANGLE = 0.72f;    ///< 折叠收拢 pitch 目标角 (rad)
static constexpr float UNFOLD_PIT_EXIT_ANGLE = 0.19f;  ///< 展开后 pitch 复位角 (rad)
static constexpr float FOLD_PIT_STOW_START_PROGRESS = 0.0f;  ///< 折叠联动 pitch 起始进度 [0,1]
static constexpr float FOLD_PIT_STOW_END_PROGRESS = 0.90f;   ///< 折叠联动 pitch 到位进度 [0,1]
static constexpr float UNFOLD_PIT_START_PROGRESS = 0.0f;     ///< 展开联动 pitch 起始进度 [0,1]
static constexpr float UNFOLD_PIT_END_PROGRESS = 0.90f;      ///< 展开联动 pitch 到位进度 [0,1]
static constexpr float FOLD_ALIGN_THRESHOLD = 0.03f;   ///< 对齐判定阈值 (rad)
static constexpr float FOLD_UNFOLD_DONE_THRESHOLD = 0.08f;  ///< 展开到位判定阈值 (rad)
static constexpr float FOLD_SETTLED_OMEGA = 0.3f;           ///< 展开到位角速度阈值 (rad/s)
static constexpr float FOLD_HOLD_TORQUE = 2.8f;        ///< 展开态保持力矩 (N·m)
static constexpr float FOLD_MIT_KD = 2.1f;             ///< 折叠电机 MIT 速度阻尼
static constexpr float FOLD_MAX_VEL = 5.5f;            ///< 折叠最大角速度 (rad/s)
static constexpr float FOLD_MAX_ACC = 45.0f;           ///< 折叠启动角加速度限幅 (rad/s²)
static constexpr float FOLD_BRAKE_DECEL = 18.0f;       ///< 折叠制动包络减速度 (rad/s²)
static constexpr float FOLD_BRAKE_DECEL_RATE = 36.0f;  ///< 折叠速度指令下降/反向斜率限幅 (rad/s²)
static constexpr float FOLD_LANDING_GAIN = 12.0f;      ///< 折叠末端线性着陆增益 (1/s)

enum class FoldStage : uint8_t {
  ALIGN_YAW,
  FOLDING,
};

enum class PitCoupleMode : uint8_t {
  NONE,
  FOLD,
  UNFOLD,
};

enum class GimbalEvent : uint8_t {
  SET_MODE_RELAX,
  SET_MODE_COMMON,
  SET_MODE_AUTOPATROL,
  SET_MODE_LOW_SENSITIVITY,
  SET_MODE_COSTOM,  // 自定义路径规划
  SET_MODE_FOLD     // 折叠模式
};

class Gimbal {
 public:
  /**
   * @brief 云台配置参数。
   *        Gimbal configuration parameters.
   */
  struct Param {
    uint32_t task_stack_depth;  ///< 线程栈深
    ///< Thread stack depth
    LibXR::PID<float>::Param pid_yaw_angle;  ///< yaw 角度环 PID
    ///< Yaw angle-loop PID
    LibXR::PID<float>::Param pid_yaw_omega;  ///< yaw 角速度环 PID
    ///< Yaw angular-velocity-loop PID
    LibXR::PID<float>::Param pid_pit_angle;  ///< pitch 角度环 PID
    ///< Pitch angle-loop PID
    LibXR::PID<float>::Param pid_pit_omega;  ///< pitch 角速度环 PID
    ///< Pitch angular-velocity-loop PID
    LibXR::PID<float>::Param pid_fold_angle;     ///< fold 角度环 PID
    LibXR::PID<float>::Param pid_fold_omega;     ///< fold 角速度环 PID
    float pit_max_angle;  ///< pitch 电机角度上限 (rad)，上下限均为 0 时不限位
    ///< Pitch motor angle upper limit (rad); limiting is disabled when both
    ///< limits are 0
    float pit_min_angle;  ///< pitch 电机角度下限 (rad)
    ///< Pitch motor angle lower limit (rad)
    float pit_lc;  ///< pitch 质心距离 (m，水平向上为正) 乘以质心重力 (N)
    ///< Pitch center-of-mass distance (m, positive upward from the
    ///< horizontal) times its weight (N)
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
    ///< True when the pitch motor angle and the Euler angle have the same
    ///< direction
    LibXR::Thread::Priority thread_priority;  ///< 线程优先级
    ///< Thread priority
    const char* euler_topic_name;  ///< 订阅的云台姿态欧拉角 Topic 名称
    ///< Name of the subscribed gimbal Euler angle Topic
    const char* gyro_topic_name;  ///< 订阅的云台角速度 Topic 名称
    ///< Name of the subscribed gimbal angular velocity Topic
    const char* gimbal_cmd_topic_name;  ///< 订阅的云台控制命令 Topic 名称
    ///< Name of the subscribed gimbal command Topic
  };

  /**
   * @brief 构造 Gimbal，创建控制线程并注册模式事件。
   *        Construct Gimbal, create the control thread and register the mode
   * events.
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
  Gimbal(
      CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Motor& motor_fold,
      Referee* referee,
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
                            .pid_fold_angle = {.k = 0.0f,
                                               .p = 0.0f,
                                               .i = 0.0f,
                                               .d = 0.0f,
                                               .i_limit = 0.0f,
                                               .out_limit = 0.0f,
                                               .cycle = false},
                            .pid_fold_omega = {.k = 0.0f,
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
                            .gimbal_cmd_topic_name = "gimbal_cmd"})
      : cmd_(cmd),
        pid_yaw_angle_(param.pid_yaw_angle),
        pid_yaw_omega_(param.pid_yaw_omega),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        pid_fold_angle_(param.pid_fold_angle),
        pid_fold_omega_(param.pid_fold_omega),
        motor_yaw_(&motor_yaw),
        motor_pit_(&motor_pit),
        motor_fold_(&motor_fold),
        pit_max_angle_(param.pit_max_angle),
        pit_min_angle_(param.pit_min_angle),
        pit_lc_(param.pit_lc),
        pit_theta_(param.pit_theta),
        yaw_k_(param.yaw_k),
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
        referee_(referee) {
    UNUSED(referee_);

    thread_.Create(this, ThreadFunc, "GimbalThread", param.task_stack_depth,
                   param.thread_priority);
    auto lost_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id) {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->SetMode(GimbalEvent::SET_MODE_RELAX);
        },
        this);

    auto start_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id) {
          UNUSED(in_isr);
          UNUSED(event_id);
          gimbal->SetMode(GimbalEvent::SET_MODE_RELAX);
        },
        this);

    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id) {
          UNUSED(in_isr);
          gimbal->SetMode(static_cast<GimbalEvent>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_ctrl_callback);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, start_ctrl_callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_RELAX),
                           callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_COMMON),
                           callback);
    gimbal_event_.Register(
        static_cast<uint32_t>(GimbalEvent::SET_MODE_AUTOPATROL), callback);
    gimbal_event_.Register(
        static_cast<uint32_t>(GimbalEvent::SET_MODE_LOW_SENSITIVITY), callback);
    gimbal_event_.Register(static_cast<uint32_t>(GimbalEvent::SET_MODE_FOLD),
                           callback);
  };

  /**3
   * @brief 云台控制主线程 —— 500Hz 控制循环
   * @param gimbal Gimbal 实例指针
   * @details
   *
   */
  static void ThreadFunc(Gimbal* gimbal) {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> cmd_suber(
        gimbal->gimbal_cmd_topic_name_);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        gimbal->euler_topic_name_);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        gimbal->gyro_topic_name_);
    cmd_suber.StartWaiting();
    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();

    gimbal->last_online_time_ = LibXR::Timebase::GetMicroseconds();

    while (true) {
      if (cmd_suber.Available()) {
        gimbal->cmd_data_ = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }
      if (euler_suber.Available()) {
        gimbal->euler_ = euler_suber.GetData();
        gimbal->euler_.Pitch() *= -1.0f;
        euler_suber.StartWaiting();
      }
      if (gyro_suber.Available()) {
        gimbal->gyro_data_ = gyro_suber.GetData();
        gimbal->gyro_data_.y() *= -1.0f;
        gyro_suber.StartWaiting();
      }

      gimbal->Update();
      gimbal->ParseCMD();
      gimbal->Control();
      LibXR::Thread::Sleep(2);
    }
  };

  /**
   * @brief 更新电机反馈及计算 dt
   * @details
   */
  void Update() {
    auto update_motor = [](Motor* motor, uint32_t& no_response_count) {
      const LibXR::ErrorCode STATUS = motor->Update();
      if (STATUS == LibXR::ErrorCode::OK) {
        no_response_count = 0U;
      } else if (STATUS == LibXR::ErrorCode::NO_RESPONSE &&
                 no_response_count < UINT32_MAX) {

      }
    };

    update_motor(motor_yaw_, motor_yaw_no_response_count);
    update_motor(motor_pit_, motor_pit_no_response_count);

    motor_yaw_feedback_ = motor_yaw_->GetFeedback();
    motor_pit_feedback_ = motor_pit_->GetFeedback();

    if (motor_fold_ != nullptr) {
      update_motor(motor_fold_, motor_fold_no_response_count);
      motor_fold_feedback_ = motor_fold_->GetFeedback();
    }

    auto now = LibXR::Timebase::GetMicroseconds();
    this->dt_ = (now - this->last_online_time_).ToSecondf();
    this->last_online_time_ = now;

      abs_angle_pit_ = motor_pit_feedback_.abs_angle - pit_zero_;
      abs_angle_yaw_ = motor_yaw_feedback_.abs_angle - yaw_zero_;

    topic_yaw_angle_.Publish(abs_angle_yaw_);
    topic_pit_angle_.Publish(abs_angle_pit_);
  }

  /**
   * @brief 解析云台控制命令 —— 将操作手/AI 输入转换为目标角度
   * @details
   */
  void ParseCMD() {
    // 检测到遥控器离线直接切换到RELAX 模式
    if (!cmd_.Online()) {
      SetMode(GimbalEvent::SET_MODE_RELAX);
    } else if (cmd_data_.isfold && !last_fold_notify_ &&
               current_mode_ != GimbalEvent::SET_MODE_RELAX) {
      if (current_mode_ == GimbalEvent::SET_MODE_FOLD) {
        SetMode(mode_before_fold_);
      } else {
        mode_before_fold_ = current_mode_;
        SetMode(GimbalEvent::SET_MODE_FOLD);
      }
    }
    last_fold_notify_ = cmd_data_.isfold;
    // 确保不在自定义规划路径模式
    if (cmd_.GetCtrlMode() == CMD::Mode::CMD_OP_CTRL) {
      if (current_mode_ == GimbalEvent::SET_MODE_LOW_SENSITIVITY) {
        target_yaw_cmd_ += cmd_data_.yaw * this->dt_ * GIMBAL_MAX_SPEED * 0.1f;
        target_pit_cmd_ += cmd_data_.pit * this->dt_ * GIMBAL_MAX_SPEED * 0.1f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
      } else if (current_mode_ == GimbalEvent::SET_MODE_COMMON) {
        target_yaw_cmd_ += cmd_data_.yaw * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
        target_pit_cmd_ += cmd_data_.pit * this->dt_ * GIMBAL_MAX_SPEED * 1.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
      } else if (current_mode_ == GimbalEvent::SET_MODE_FOLD) {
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
        target_pit_cmd_ = -cmd_data_.pit;
        target_pit_dot_ = -cmd_data_.pit_dot;
        target_pit_ddot_ = -cmd_data_.pit_ddot;
        target_yaw_dot_ = cmd_data_.yaw_dot;
        target_yaw_ddot_ = cmd_data_.yaw_ddot;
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
          target_yaw_cmd_ += 0.05 * dt_;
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
   * @brief 云台控制输出 —— 串级 PID + 前馈 + 电机驱动
   * @details
   *
   */
  void Control() {
    // this->torque_ = -this->pit_lc_ * sinf(euler_.Pitch() +
    // this->pit_theta_);
    out_pit = 0.0f;
    float out_yaw = 0.0f;
    float target_pit_angle = 0.0f;
    float target_yaw_angle = 0.0f;
    float target_yaw_cmd_float = 0.0f;

    if (current_mode_ == GimbalEvent::SET_MODE_RELAX) {
      motor_yaw_->Relax();
      motor_pit_->Relax();
      if (motor_fold_ != nullptr) {
        motor_fold_->Relax();
      }
      return;
    }

    PitchLimit(target_pit_cmd_, euler_.Pitch(), motor_pit_feedback_.abs_angle,
               pit_max_angle_, pit_min_angle_, reverse_flag_);

    if (motor_fold_ != nullptr) {
      if (current_mode_ == GimbalEvent::SET_MODE_FOLD) {
        switch (fold_process) {
          case FoldStage::ALIGN_YAW:
            target_yaw_angle = yaw_zero_;
            target_yaw_cmd_float = 0.0f;
            Motor_to_Euler(target_yaw_cmd_float, motor_yaw_feedback_.abs_angle,
                           target_yaw_angle, euler_.Yaw(), reverse_flag_);
            target_yaw_cmd_ = target_yaw_cmd_float;
            if (AtAbsTarget(euler_.Yaw(), target_yaw_cmd_float,
                            FOLD_ALIGN_THRESHOLD)) {
              fold_process = FoldStage::FOLDING;
            }
            break;
          case FoldStage::FOLDING:
            target_fold_goal_ = FOLD_TARGET_ANGLE;
            if (motor_fold_feedback_.state == 1) {
              const float FOLD_PROGRESS = std::clamp(
                  (UNFOLD_TARGET_ANGLE - motor_fold_feedback_.position) /
                      FOLD_STROKE,
                  0.0f, 1.0f);
              target_pit_angle = ComputeCoupledPitchAngle(
                  FOLD_PROGRESS, FOLD_PIT_STOW_ANGLE,
                  FOLD_PIT_STOW_START_PROGRESS, FOLD_PIT_STOW_END_PROGRESS,
                  PitCoupleMode::FOLD);
              Motor_to_Euler(target_pit_cmd_, motor_pit_feedback_.abs_angle,
                             target_pit_angle, euler_.Pitch(), reverse_flag_);
            }
            break;
        }

      } else {
        target_fold_goal_ = UNFOLD_TARGET_ANGLE;
        if (fold_process != FoldStage::ALIGN_YAW &&
            motor_fold_feedback_.state == 1) {
          const float UNFOLD_PROGRESS = std::clamp(
              (motor_fold_feedback_.position - FOLD_TARGET_ANGLE) / FOLD_STROKE,
              0.0f, 1.0f);
          target_pit_angle = ComputeCoupledPitchAngle(
              UNFOLD_PROGRESS, UNFOLD_PIT_EXIT_ANGLE,
              UNFOLD_PIT_START_PROGRESS, UNFOLD_PIT_END_PROGRESS,
              PitCoupleMode::UNFOLD);
          Motor_to_Euler(target_pit_cmd_, motor_pit_feedback_.abs_angle,
                         target_pit_angle, euler_.Pitch(), reverse_flag_);
          const bool FOLD_UNFOLDED =
              (std::fabs(UNFOLD_TARGET_ANGLE - motor_fold_feedback_.position) <=
               FOLD_UNFOLD_DONE_THRESHOLD) &&
              (std::fabs(motor_fold_feedback_.omega) <= FOLD_SETTLED_OMEGA);
          if (FOLD_UNFOLDED &&
              AtAbsTarget(euler_.Pitch(), target_pit_cmd_,
                          FOLD_ALIGN_THRESHOLD)) {
            fold_process = FoldStage::ALIGN_YAW;
            pit_couple_mode_ = PitCoupleMode::NONE;
          }
        }
      }

      target_fold_ = target_fold_goal_;
      if (motor_fold_feedback_.state != 1) {
        fold_vel_ctrl_.Reset();
        target_fold_ = motor_fold_feedback_.position;
        target_fold_omega_ = 0.0f;
      } else {
        target_fold_omega_ = fold_vel_ctrl_.Update(
            target_fold_goal_, motor_fold_feedback_.position, dt_,
            pid_fold_angle_.OutLimit());
      }
    }

    Solve(out_pit, out_yaw, target_pit_cmd_, target_yaw_cmd_, dt_);
    if (motor_fold_ != nullptr) {
      out_fold = SolveFold(dt_);
    }

    auto yaw_motor_cmd =
        Motor::MotorCmd({.mode = Motor::ControlMode::MODE_TORQUE,
                         .torque = out_yaw,
                         .velocity = last_yaw_omega_,
                         .kd = 2.0});
    auto pit_motor_cmd = Motor::MotorCmd({
        .mode = Motor::ControlMode::MODE_MIT,
        .torque = out_pit,
        .velocity = target_pit_velocity_,
        .kd = 2.0f,
    });

    auto motor_control = [&](Motor* motor, const Motor::Feedback& fb,
                             const Motor::MotorCmd& cmd) {
      if (fb.state == 0) {
        motor->Enable();
      } else if (fb.state != 0 and fb.state != 1) {
        motor->ClearError();
      } else {
        motor->Control(cmd);
      }
    };

    motor_control(motor_pit_, motor_pit_feedback_, pit_motor_cmd);
    motor_control(motor_yaw_, motor_yaw_feedback_, yaw_motor_cmd);
    if (motor_fold_ != nullptr) {
      auto fold_motor_cmd = Motor::MotorCmd(
          {.mode = Motor::ControlMode::MODE_MIT,
           .torque = out_fold,
           .velocity = target_fold_omega_,
           .kd = FOLD_MIT_KD});
      motor_control(motor_fold_, motor_fold_feedback_, fold_motor_cmd);
    }
  }

  void OnMonitor() {}

  LibXR::Event& GetEvent() { return gimbal_event_; }

 private:
  CMD& cmd_;  ///< 控制命令模块引用

  /* ---- PID 控制器 ---- */
  LibXR::PID<float> pid_yaw_angle_;  ///< Yaw 轴角度环 PID
  LibXR::PID<float> pid_yaw_omega_;  ///< Yaw 轴角速度环 PID
  LibXR::PID<float> pid_pit_angle_;  ///< Pitch 轴角度环 PID
  LibXR::PID<float> pid_pit_omega_;  ///< Pitch 轴角速度环 PID
  LibXR::PID<float> pid_fold_angle_;
  LibXR::PID<float> pid_fold_omega_;

  Motor* motor_yaw_;               ///< Yaw 轴电机
  Motor* motor_pit_;               ///< Pitch 轴电机
  Motor* motor_fold_;              ///< 折叠电机
  [[maybe_unused]] float torque_;  ///< 重力补偿扭矩（调试用，暂不使用）

  /* ---- 电机反馈 ---- */
  Motor::Feedback motor_yaw_feedback_;   ///< Yaw 电机反馈
  Motor::Feedback motor_pit_feedback_;   ///< Pitch 电机反馈
  Motor::Feedback motor_fold_feedback_;  ///< 折叠电机反馈
  uint32_t motor_pit_no_response_count = 0U;   ///< Pitch 电机连续无反馈计数
  uint32_t motor_yaw_no_response_count = 0U;   ///< Yaw 电机连续无反馈计数
  uint32_t motor_fold_no_response_count = 0U;  ///< Fold 电机连续无反馈计数

  CMD::GimbalCMD cmd_data_{};             ///< 当前云台控制命令
  Eigen::Matrix<float, 3, 1> gyro_data_;  ///< 陀螺仪数据 (IMU)
  LibXR::EulerAngle<float> euler_;        ///< 当前欧拉角

  LibXR::Event gimbal_event_;                               ///< 云台事件处理器
  GimbalEvent current_mode_ = GimbalEvent::SET_MODE_RELAX;  ///< 当前云台模式
  GimbalEvent mode_before_fold_ =
      GimbalEvent::SET_MODE_COMMON;  ///< 进入折叠前的云台模式
  bool last_fold_notify_ = false;    ///< 上一周期的折叠信号状态

  LibXR::Topic topic_yaw_angle_ = LibXR::Topic::CreateTopic<float>(
      "yawmotor_angle");  ///< Yaw 电机角度 Topic
  LibXR::Topic topic_pit_angle_ = LibXR::Topic::CreateTopic<float>(
      "pitchmotor_angle");  ///< Pitch 电机角度 Topic

  const char* euler_topic_name_;
  const char* gyro_topic_name_;
  const char* gimbal_cmd_topic_name_;
  Referee* referee_;

  /* ---- 物理参数 ---- */
  float pit_max_angle_ = 0.0f;               ///< Pitch 轴最大角度限制 (rad)
  float pit_min_angle_ = 0.0f;               ///< Pitch 轴最小角度限制 (rad)
  [[maybe_unused]] float pit_lc_ = 0.0f;     ///< Pitch 质心距离 × 重力 (m·N)
  [[maybe_unused]] float pit_theta_ = 0.0f;  ///< Pitch 质心与重力轴线夹角 (rad)
  float yaw_k_ = 0.0f;                       ///< Yaw 轴阻尼系数
  float j_pit_ = 0.0f;                       ///< Pitch 轴转动惯量 (kg·m²)
  float j_yaw_ = 0.0f;                       ///< Yaw 轴转动惯量 (kg·m²)

  /* ---- 前馈/目标值 ---- */
  float target_yaw_dot_ = 0.0f;   ///< 目标 Yaw 角速度 (rad/s)
  float target_yaw_ddot_ = 0.0f;  ///< 目标 Yaw 角加速度 (rad/s²)
  float target_pit_dot_ = 0.0f;   ///< 目标 Pitch 角速度 (rad/s)
  float target_pit_ddot_ = 0.0f;  ///< 目标 Pitch 角加速度 (rad/s²)

  LibXR::CycleValue<float> pit_zero_ = 0.0f;  ///< Pitch 轴零点偏移
  LibXR::CycleValue<float> yaw_zero_ = 0.0f;  ///< Yaw 轴零点偏移

  LibXR::MillisecondTimestamp patrol_start_time = 0.0f;  ///< 巡逻开始时间

  /* ---- 折叠距离制动包络 + 非对称加速度限幅控制器 ---- */
  class FoldBrakeController {
   public:
    FoldBrakeController(float max_vel, float max_acc, float max_dec,
                        float end_gain, float max_dec_rate)
        : max_vel_(max_vel),
          max_acc_(max_acc),
          max_dec_(max_dec),
          end_gain_(end_gain),
          max_dec_rate_(max_dec_rate) {}

    void Reset() { vel_cmd_ = 0.0f; }

    float Update(float target_pos, float current_pos, float dt,
                 float max_vel_limit) {
      if (!std::isfinite(target_pos) || !std::isfinite(current_pos) ||
          !std::isfinite(dt) || dt <= 0.0f) {
        return vel_cmd_;
      }

      const float STEP_DT = std::min(dt, MAX_STEP_DT);
      const float EFFECTIVE_MAX_VEL =
          (std::isfinite(max_vel_limit) && max_vel_limit > 0.0f)
              ? std::min(max_vel_, max_vel_limit)
              : max_vel_;

      // C1 连续制动包络：远端按 sqrt(2*a_dec*d) 恒减速，末端切入 k_end*d 线性软着陆
      const float ERR = target_pos - current_pos;
      const float ABS_ERR = std::fabs(ERR);
      const float TRANS_DIST = max_dec_ / (end_gain_ * end_gain_);
      float speed = 0.0f;
      if (ABS_ERR <= TRANS_DIST) {
        speed = end_gain_ * ABS_ERR;
      } else {
        speed = std::sqrt(2.0f * max_dec_ * (ABS_ERR - 0.5f * TRANS_DIST));
      }
      speed = std::min(speed, EFFECTIVE_MAX_VEL);
      const float VEL_ENV = (ERR >= 0.0f) ? speed : -speed;

      // 非对称斜率限幅：加速段受限于 max_acc_，减速/反向段受限于 max_dec_rate_
      const bool IS_ACCEL = (VEL_ENV * vel_cmd_ >= 0.0f) &&
                            (std::fabs(VEL_ENV) > std::fabs(vel_cmd_));
      const float MAX_DELTA = (IS_ACCEL ? max_acc_ : max_dec_rate_) * STEP_DT;
      vel_cmd_ += std::clamp(VEL_ENV - vel_cmd_, -MAX_DELTA, MAX_DELTA);
      vel_cmd_ = std::clamp(vel_cmd_, -EFFECTIVE_MAX_VEL, EFFECTIVE_MAX_VEL);
      return vel_cmd_;
    }

   private:
    static constexpr float MAX_STEP_DT = 0.05f;

    float max_vel_;
    float max_acc_;
    float max_dec_;
    float end_gain_;
    float max_dec_rate_;
    float vel_cmd_ = 0.0f;
  };

  /* ---- 运行状态 ---- */
  float target_pit_cmd_ = 0.0f;  ///< 目标 Pitch 角度
  float target_pit_velocity_ = 0.0f;  ///< 目标 Pitch 角速度
  float target_fold_goal_ = UNFOLD_TARGET_ANGLE;  ///< 折叠目标终点位置 (rad)
  float target_fold_ = UNFOLD_TARGET_ANGLE;       ///< 当前折叠目标位置 (rad)
  FoldBrakeController fold_vel_ctrl_{FOLD_MAX_VEL, FOLD_MAX_ACC,
                                     FOLD_BRAKE_DECEL, FOLD_LANDING_GAIN,
                                     FOLD_BRAKE_DECEL_RATE};
  float target_fold_omega_ = 0.0f;
  float patrol_range_ = 0.0f;
  float patrol_omega_ = 0.0f;
  float out_fold = 0.0f;
  float force_fold = 0.0f;
  FoldStage fold_process = FoldStage::ALIGN_YAW;
  PitCoupleMode pit_couple_mode_ = PitCoupleMode::NONE;
  float pit_couple_start_angle_ = 0.0f;
  float pit_couple_start_progress_ = 0.0f;
  float out_pit = 0.0;
  float gf = 0.0f;
  float ff = 0.0f;
  LibXR::CycleValue<float> target_yaw_cmd_ =
      0.0f;                      //< 目标 Yaw 角度（CycleValue）
  float abs_angle_yaw_ = 0.0f;   ///< Yaw 绝对角度（经过零点偏移）
  float abs_angle_pit_ = 0.0f;   ///< Pitch 绝对角度（经过零点偏移）
  float last_pit_omega_ = 0.0f;  ///< 上次 Pitch 角速度（用于前馈微分）
  float last_yaw_omega_ = 0.0f;  ///< 上次 Yaw 角速度（用于前馈微分）
  float reverse_flag_ = 1.0f;  ///< Pitch 反转标志（1.0 或 -1.0）
  float dt_ = 0.0f;            ///< 控制周期 (s)
  LibXR::MicrosecondTimestamp last_online_time_;  ///< 上次在线时间戳
  LibXR::Thread thread_;

  uint32_t life = 0;

  /*----------工具函数--------------------------------*/
  /**
   * @brief Pitch轴角度限位
   *
   * @param target_pit 目标Pitch角度
   * @param now_eulr_angle 当前Pitch欧拉角
   * @param now_motor_angle 当前Pitch电机角度
   * @param motor_max 电机最大角度
   * @param motor_min 电机最小角度
   * @param sign 方向符号
   */
  void PitchLimit(float& target_pit, float now_eulr_angle,
                  float now_motor_angle, float motor_max, float motor_min,
                  float sign) {
    if ((motor_max == 0.0f) && (motor_min == 0.0f)) {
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

  void Motor_to_Euler(float& target_cmd,
                      LibXR::CycleValue<float>& now_motor_abs_angle,
                      float& taget_motor_angle, float& now_euler_angle,
                      float sign) {
    target_cmd =
        now_euler_angle +
        (LibXR::CycleValue<float>(taget_motor_angle) - now_motor_abs_angle) /
            sign;
  }

  bool AtAbsTarget(float& now_euler_angle, float& target_motor_cmd,
                   float threshold) {
    return std::fabs(target_motor_cmd - now_euler_angle) < threshold;
  }

  float ComputeCoupledPitchAngle(float progress, float target_angle,
                                 float start_progress, float end_progress,
                                 PitCoupleMode mode) {
    if (pit_couple_mode_ != mode) {
      pit_couple_mode_ = mode;
      pit_couple_start_angle_ =
          static_cast<float>(motor_pit_feedback_.abs_angle);
      pit_couple_start_progress_ = std::max(progress, start_progress);
    }
    const float SPAN = end_progress - pit_couple_start_progress_;
    const float RATIO =
        (SPAN > 1e-4f)
            ? std::clamp((progress - pit_couple_start_progress_) / SPAN, 0.0f,
                         1.0f)
            : 1.0f;
    return pit_couple_start_angle_ +
           (target_angle - pit_couple_start_angle_) * RATIO;
  }

  /**
   * @brief 解算PID控制输出
   *
   * @param pit_output Pitch轴输出引用
   * @param yaw_output Yaw轴输出引用
   * @param target_pit_angle 目标Pitch角度
   * @param target_yaw_angle 目标Yaw角度
   * @param dt_ 时间间隔
   */
  /**
   * @brief 串级 PID 解算 —— 云台 pitch / yaw 控制的核心算法
   * @param[out] pit_output Pitch 电机扭矩输出
   * @param[out] yaw_output Yaw 电机扭矩输出
   * @param target_pit_angle 目标 Pitch 角度
   * @param target_yaw_angle 目标 Yaw 角度（CycleValue，自动处理环绕）
   * @param dt 控制周期（s）
   */
  void Solve(float& pit_output, float& yaw_output, float target_pit_angle,
             const LibXR::CycleValue<float>& target_yaw_angle, float dt) {
    float target_pit_omega =
        pid_pit_angle_.Calculate(target_pit_angle, euler_.Pitch(), dt) /*+
        target_pit_dot_*/;
    target_pit_velocity_ = target_pit_omega;

    float ff_pit =
        JFeedforward(target_pit_omega, last_pit_omega_, dt, j_pit_)/* +
        j_pit_ * target_pit_ddot_*/;
    float gravity_ff_pit =
        this->pit_lc_ * sinf(euler_.Pitch() + this->pit_theta_);

    gf = gravity_ff_pit;
    ff = ff_pit;

    float fb_pit =
        pid_pit_omega_.Calculate(target_pit_omega, gyro_data_.y(), dt);

    pit_output = fb_pit + /*ff_pit +*/ gravity_ff_pit;
    last_pit_omega_ = target_pit_omega;

    float yaw_error = target_yaw_angle - euler_.Yaw();
    float target_yaw_omega = pid_yaw_angle_.Calculate(yaw_error, 0.0f, dt);
    float ff_yaw = JFeedforward(target_yaw_omega, last_yaw_omega_, dt, j_yaw_);
    float fb_yaw =
        pid_yaw_omega_.Calculate(target_yaw_omega, gyro_data_.z(), dt);
    yaw_output = /*ff_yaw +*/ fb_yaw + motor_yaw_feedback_.omega * yaw_k_;
    last_yaw_omega_ = target_yaw_omega;
  }


  /**
   * @brief Fold 轴速度环 + 展开保持力矩解算
   * @param dt 控制周期（s）
   * @return Fold 电机扭矩输出
   */
  float SolveFold(float dt) {
    force_fold = (current_mode_ != GimbalEvent::SET_MODE_FOLD)
                     ? FOLD_HOLD_TORQUE
                     : 0.0f;
    return pid_fold_omega_.Calculate(target_fold_omega_,
                                     motor_fold_feedback_.omega, dt) +
           force_fold;
  }

  /**
   * @brief 转动惯量前馈计算
   *
   * @param target_omega 目标角速度
   * @param last_omega 上一次角速度
   * @param dt_ 时间间隔
   * @param J 转动惯量 kg*m^2
   * @return float 前馈值
   */
  static float JFeedforward(float target_omega, float last_omega, float dt_,
                            float J) {
    float feedforward = 0.0f;
    float delta_omega = target_omega - last_omega;
    feedforward = (J * delta_omega / dt_);
    return feedforward;
  }

  void ResetPID() {
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    pid_yaw_angle_.Reset();
    pid_yaw_omega_.Reset();
    if (motor_fold_ != nullptr) {
      pid_fold_angle_.Reset();
      pid_fold_omega_.Reset();
    }
  }

  /**
   * @brief 设置云台模式 —— 模式切换时的状态重置
   * @param gimbal_event
   * 云台事件类型（RELAX/COMMON/AUTOPATROL/LOW_SENSITIVITY）
   * @details
   */
  void SetMode(GimbalEvent gimbal_event) {
    if (gimbal_event == current_mode_) {
      return;
    };
    if ((current_mode_ == GimbalEvent::SET_MODE_COMMON &&
         gimbal_event == GimbalEvent::SET_MODE_LOW_SENSITIVITY) ||
        (current_mode_ == GimbalEvent::SET_MODE_LOW_SENSITIVITY &&
         gimbal_event == GimbalEvent::SET_MODE_COMMON)) {
      current_mode_ = gimbal_event;
      return;
    }

    current_mode_ = gimbal_event;

    switch (gimbal_event) {
      case GimbalEvent::SET_MODE_RELAX:
        motor_yaw_->Relax();
        motor_pit_->Relax();
        if (motor_fold_ != nullptr) {
          motor_fold_->Relax();
          fold_vel_ctrl_.Reset();
          target_fold_goal_ = UNFOLD_TARGET_ANGLE;
          target_fold_ = UNFOLD_TARGET_ANGLE;
          target_fold_omega_ = 0.0f;
          pit_couple_mode_ = PitCoupleMode::NONE;
        }
        ResetPID();
        target_pit_cmd_ = 0.0f;
        target_yaw_cmd_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;

      case GimbalEvent::SET_MODE_COMMON:
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        ResetPID();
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
        ResetPID();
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
        ResetPID();
        last_pit_omega_ = 0.0f;
        last_yaw_omega_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        break;

      case GimbalEvent::SET_MODE_FOLD:
        target_pit_cmd_ = euler_.Pitch();
        target_yaw_cmd_ = euler_.Yaw();
        ResetPID();
        last_pit_omega_ = 0.0f;
        last_yaw_omega_ = 0.0f;
        target_yaw_dot_ = 0.0f;
        target_yaw_ddot_ = 0.0f;
        target_pit_dot_ = 0.0f;
        target_pit_ddot_ = 0.0f;
        fold_process = FoldStage::ALIGN_YAW;
        pit_couple_mode_ = PitCoupleMode::NONE;
        break;
      default:
        break;
    }
  }
};

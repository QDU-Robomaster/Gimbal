#pragma once
#include "Motor.hpp"
#include "cycle_value.hpp"
#include "pid.hpp"
#include "topic.hpp"

class FoldGimbal {
 public:
  struct Param {
    LibXR::PID<float>::Param pid_fold_angle{}, pid_fold_omega{},
        pid_fold_velocity{};
    float clear_pitch = 0.42f;
    float align_yaw = 0.35f;
    float folded_pitch = 0.07f;
    float folded_position = -2.55f;
    float open_position = -1.32f;
    float velocity_gain = 0.0017f;
  };
  struct folddata {
    float euler_yaw_angle = 0;
    bool is_folded = false;
    bool is_folding = false;
  };
  explicit FoldGimbal(const Param& p)
      : param_(p),
        angle_(p.pid_fold_angle),
        omega_(p.pid_fold_omega),
        velocity_(p.pid_fold_velocity) {}
  void Reset(bool folding) {
    angle_.Reset();
    omega_.Reset();
    velocity_.Reset();
    if (folding) stage_ = Stage::Clear;
    data_.is_folding = folding;
    data_.is_folded = false;
    topic_.Publish(data_);
  }
  float Calculate(float pit, float yaw, float motor_pit, float motor_yaw,
                  float sign, float& target_pit,
                  LibXR::CycleValue<float>& target_yaw,
                  const Motor::Feedback& feedback, float dt) {
    const auto& p = param_;
    float target = p.open_position;
    auto pitch_to = [&](float position, float tolerance) {
      float error = LibXR::CycleValue<float>(position) - motor_pit;
      target_pit = pit + error / sign;
      return std::fabs(error) < tolerance;
    };
    if (data_.is_folding) {
      switch (stage_) {
        case Stage::Clear:
          if (pitch_to(p.clear_pitch, 0.04f)) stage_ = Stage::Align;
          break;
        case Stage::Align: {
          float error = LibXR::CycleValue<float>(p.align_yaw) - motor_yaw;
          target_yaw = yaw + error / sign;
          if (std::fabs(error) < 0.04f) stage_ = Stage::Close;
          break;
        }
        case Stage::Close:
          target = p.folded_position;
          data_.euler_yaw_angle = yaw;
          if (pitch_to(p.folded_pitch, 0.07f)) stage_ = Stage::Hold;
          break;
        case Stage::Hold:
          target = p.folded_position;
          break;
      }
    } else if (stage_ != Stage::Clear && pitch_to(p.clear_pitch, 0.04f)) {
      stage_ = Stage::Clear;
    }
    data_.is_folded = data_.is_folding && stage_ == Stage::Hold;
    topic_.Publish(data_);
    float rate = angle_.Calculate(target, feedback.position, dt);
    return omega_.Calculate(rate, feedback.omega, dt) +
           p.velocity_gain * velocity_.Calculate(rate, feedback.omega, dt);
  }

 private:
  enum class Stage { Clear, Align, Close, Hold };
  Stage stage_ = Stage::Clear;
  Param param_;
  LibXR::PID<float> angle_, omega_, velocity_;
  folddata data_;
  LibXR::Topic topic_ =
      LibXR::Topic::CreateTopic<folddata>("fold_yawmotor_angle");
};

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "ident_generator.hpp"

// Runs on the existing Gimbal thread. One capture is exported before starting the next.
class GimbalMbcIdentification
{
 public:
  struct Param
  {
    float pit_euler_min;
    float pit_euler_max;
    float pitch_limit_margin;
    float yaw_half_amp;
    float pitch_center = -0.12f;
    float sine_amp = 0.06f;
    float friction_speed = 0.20f;
    float friction_half_amp = 0.28f;
    float yaw_speed = 1.25f;
  };

  struct Sample
  {
    uint32_t t_us;
    float pit, yaw, gyro_pit, gyro_yaw, u_pit, u_yaw;
  };

  enum class Status : uint32_t
  {
    IDLE, PREPARING, RUNNING, DONE, STOPPED, NOT_READY, BAD_INPUT,
    OUT_OF_RANGE, SETTLE_TIMEOUT, CAPTURE_FULL
  };

  static GimbalMbcIdentification* Create(const Param& param)
  {
    static GimbalMbcIdentification capture(param);
    return &capture;
  }

  // Ozone: 1 pitch sweep, 2 pitch sine, 3 yaw traverse, 4 stop, 5 pitch friction.
  volatile uint32_t command_ = 0;
  volatile Status status_ = Status::IDLE;
  volatile float sweep_speed_ = 0.08f;
  volatile float pitch_center_;
  volatile float sine_hz_ = 1.5f;
  volatile float sine_amp_;
  volatile float yaw_speed_;
  volatile float friction_speed_;
  volatile float friction_half_amp_;
  volatile uint32_t cycles_ = 0;  // 0 selects the default number of cycles for the mode.
  volatile float pitch_min_ = 0.0f;
  volatile float pitch_max_ = 0.0f;
  volatile uintptr_t data_addr_ = 0;
  volatile uint32_t data_size_ = 0;
  volatile uint32_t count_ = 0;

  float GetPitchReferenceVelocity() const
  {
    if (trajectory_.kind == gimbal_ident::IdentState::Kind::PITCH_TRAP)
      return trajectory_.dir * trajectory_.traverse_speed;
    return 0.0f;
  }

  bool Update(bool common, bool ready, float dt, const Sample& pose,
              float pitch_lower, float pitch_upper, float& pitch_target, float& yaw_target)
  {
    const uint32_t command = command_;
    if (command != 0) command_ = 0;
    const bool owns_targets = status_ == Status::PREPARING || status_ == Status::RUNNING;
    if (!common || !ready || command == 4)
    {
      if (owns_targets)
      {
        Finish(!common || command == 4 ? Status::STOPPED : Status::NOT_READY);
        pitch_target = pose.pit;
        yaw_target = pose.yaw;
        return true;
      }
      if (command != 0 && command != 4) status_ = Status::NOT_READY;
      return false;
    }

    pitch_min_ = std::max(pitch_lower, param_.pit_euler_min) + param_.pitch_limit_margin;
    pitch_max_ = std::min(pitch_upper, param_.pit_euler_max) - param_.pitch_limit_margin;
    if (!owns_targets)
    {
      if (command == 0) return false;
      if (!Start(command, pose)) return false;
    }

    if (pose.pit < param_.pit_euler_min || pose.pit > param_.pit_euler_max)
    {
      Finish(Status::OUT_OF_RANGE);
      pitch_target = pose.pit;
      yaw_target = pose.yaw;
      return true;
    }

    if (status_ == Status::PREPARING)
    {
      const float step = 0.20f * dt;
      pitch_target_ += std::clamp(pitch_start_ - pitch_target_, -step, step);
      prep_time_ += dt;
      if (pitch_target_ == pitch_start_ && std::abs(pose.pit - pitch_start_) < 0.03f &&
          std::abs(pose.gyro_pit) < 0.07f && std::abs(pose.gyro_yaw) < 0.10f)
        settled_time_ += dt;
      else
        settled_time_ = 0.0f;
      if (settled_time_ >= 0.30f) status_ = Status::RUNNING;
      else if (prep_time_ > 10.0f) Finish(Status::SETTLE_TIMEOUT);
    }
    else if (!gimbal_ident::StepIdent(trajectory_, dt, pitch_target_, yaw_target_))
    {
      Finish(Status::DONE);
    }
    pitch_target = pitch_target_;
    yaw_target = yaw_target_;
    return true;
  }

  void Record(Sample sample)
  {
    if (status_ != Status::RUNNING) return;
    const uint32_t index = count_;
    if (index != 0 && static_cast<int32_t>(sample.t_us - next_sample_us_) < 0) return;
    if (index == CAPACITY)
    {
      Finish(Status::CAPTURE_FULL);
      return;
    }
    if (index == 0) first_sample_us_ = next_sample_us_ = sample.t_us;
    const uint32_t period_us = SamplePeriodUs();
    next_sample_us_ += period_us;
    if (static_cast<int32_t>(sample.t_us - next_sample_us_) >= 0)
      next_sample_us_ = sample.t_us + period_us;
    sample.t_us -= first_sample_us_;
    samples_[index] = sample;
    data_size_ = (index + 1) * sizeof(Sample);
    count_ = index + 1;
  }

 private:
  static constexpr uint32_t SWEEP_SAMPLE_PERIOD_US = 50000;
  static constexpr uint32_t FRICTION_SAMPLE_PERIOD_US = 20000;
  static constexpr uint32_t DYNAMIC_SAMPLE_PERIOD_US = 8000;
  static constexpr uint32_t CAPACITY = 1536;
  static constexpr float FRICTION_ACCEL = 6.0f;
  static_assert(sizeof(Sample) == 28);

  explicit GimbalMbcIdentification(const Param& param)
      : pitch_center_(param.pitch_center), sine_amp_(param.sine_amp), yaw_speed_(param.yaw_speed),
        friction_speed_(param.friction_speed), friction_half_amp_(param.friction_half_amp),
        param_(param)
  {
    data_addr_ = reinterpret_cast<uintptr_t>(samples_);
  }

  uint32_t SamplePeriodUs() const
  {
    using Kind = gimbal_ident::IdentState::Kind;
    if (trajectory_.kind == Kind::PITCH_SWEEP) return SWEEP_SAMPLE_PERIOD_US;
    if (trajectory_.kind == Kind::PITCH_TRAP) return FRICTION_SAMPLE_PERIOD_US;
    return DYNAMIC_SAMPLE_PERIOD_US;
  }

  bool Start(uint32_t command, const Sample& pose)
  {
    using Kind = gimbal_ident::IdentState::Kind;
    status_ = Status::BAD_INPUT;
    const float lo = pitch_min_;
    const float hi = pitch_max_;
    if (!(lo < hi)) return false;
    const uint32_t cycles = cycles_;
    if (cycles > 100) return false;
    const float center = pitch_center_;
    switch (command)
    {
      case 1:
      {
        const float speed = sweep_speed_;
        if (!(speed > 0.0f && speed <= 0.30f)) return false;
        trajectory_.StartPitchSweep(speed, cycles ? cycles : 1, lo, hi);
        break;
      }
      case 2:
      {
        const float hz = sine_hz_;
        const float amp = sine_amp_;
        if (!(hz >= 0.2f && hz <= 5.0f && amp > 0.0f &&
              center - amp >= lo && center + amp <= hi)) return false;
        trajectory_.StartPitchSine(center, hz, amp, cycles ? cycles : 8, lo, hi);
        break;
      }
      case 3:
      {
        const float speed = yaw_speed_;
        if (!(center >= lo && center <= hi && speed > 0.0f && speed <= 2.0f)) return false;
        trajectory_.pit_lo = lo;
        trajectory_.pit_hi = hi;
        trajectory_.StartYawTrap(center, speed, 8.0f, cycles ? cycles : 2,
                                pose.yaw, param_.yaw_half_amp);
        break;
      }
      case 5:
      {
        const float speed = friction_speed_;
        const float half_amp = friction_half_amp_;
        const float start = center - half_amp;
        const float end = center + half_amp;
        if (!(speed > 0.0f && half_amp > 0.0f && start >= lo && end <= hi)) return false;
        const float steady_time = (end - start) / speed - speed / FRICTION_ACCEL;
        if (steady_time < 0.25f) return false;
        trajectory_.StartPitchTrap(speed, FRICTION_ACCEL, cycles ? cycles : 1, start, end);
        break;
      }
      default:
        return false;
    }
    pitch_start_ = (trajectory_.kind == Kind::PITCH_SWEEP || trajectory_.kind == Kind::PITCH_TRAP)
                       ? trajectory_.pit_lo : center;
    pitch_target_ = pose.pit;
    yaw_target_ = pose.yaw;
    prep_time_ = settled_time_ = 0.0f;
    count_ = 0;
    data_size_ = 0;
    status_ = Status::PREPARING;
    return true;
  }

  void Finish(Status status)
  {
    trajectory_.Reset();
    status_ = status;
  }

  Param param_;
  gimbal_ident::IdentState trajectory_;
  float pitch_start_ = 0.0f, pitch_target_ = 0.0f;
  float yaw_target_ = 0.0f;
  float prep_time_ = 0.0f, settled_time_ = 0.0f;
  uint32_t first_sample_us_ = 0, next_sample_us_ = 0;
  Sample samples_[CAPACITY];
};

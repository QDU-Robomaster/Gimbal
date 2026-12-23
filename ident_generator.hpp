#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace gimbal_ident
{

/**
 * @brief 自动辨识激励轨迹状态机（默认工作在标准 FLU 右手系：pit < 0 为抬头）。
 *        挂接在现有串级 PID 位置环上即可，采数期间请关闭 MBC（enable_pit = false,
 *        enable_yaw = false, pit_lc = 0）。
 */
struct IdentState
{
  enum class Kind : uint8_t
  {
    IDLE,
    PITCH_SWEEP,
    PITCH_SINE,
    YAW_TRAP,
    PITCH_TRAP
  };

  Kind kind = Kind::IDLE;
  float t = 0.0f;           ///< 当前激励已运行时间 (s)
  float dir = 1.0f;         ///< 当前运动方向 (+1 / -1)
  int cycles_left = 0;      ///< 剩余往复次数

  float pit_lo = -0.30f;    ///< Pitch 安全下限 (rad, FLU 抬头侧，留 0.03~0.05 rad 裕度)
  float pit_hi = 0.06f;     ///< Pitch 安全上限 (rad, FLU 低头侧，留 0.03~0.05 rad 裕度)
  float pit_center = -0.12f;///< 正弦中心或 Yaw 扫数时固定的 Pitch 角 (rad)

  float speed = 0.08f;      ///< 扫角目标速度 (rad/s)
  float accel = 10.0f;      ///< 梯形速度加速度 (rad/s^2)
  float freq_hz = 1.5f;     ///< 正弦激励频率 (Hz)
  float amp = 0.06f;        ///< 正弦激励幅值 (rad)

  float yaw_amp = 0.8f;     ///< Yaw 梯形往复半幅值 (rad)
  float traverse_speed = 0.0f;  ///< 梯形轨迹当前速度大小 (rad/s)
  float yaw_origin = 0.0f;  ///< Yaw 往复中心角 (rad)

  void Reset()
  {
    kind = Kind::IDLE;
    t = 0.0f;
    dir = 1.0f;
    cycles_left = 0;
    traverse_speed = 0.0f;
  }

  void StartPitchSweep(float sweep_speed_rad_s, int cycles, float lo_rad, float hi_rad)
  {
    Reset();
    pit_lo = std::min(lo_rad, hi_rad);
    pit_hi = std::max(lo_rad, hi_rad);
    speed = std::fabs(sweep_speed_rad_s);
    cycles_left = std::max(1, cycles);
    dir = 1.0f;
    kind = Kind::PITCH_SWEEP;
  }

  void StartPitchSine(float center_rad, float freq_hz_in, float amp_rad, int cycles,
                      float lo_rad, float hi_rad)
  {
    Reset();
    pit_lo = std::min(lo_rad, hi_rad);
    pit_hi = std::max(lo_rad, hi_rad);
    pit_center = std::clamp(center_rad, pit_lo, pit_hi);
    freq_hz = std::max(0.05f, std::fabs(freq_hz_in));
    amp = std::fabs(amp_rad);
    cycles_left = std::max(1, cycles);
    kind = Kind::PITCH_SINE;
  }

  void StartYawTrap(float fixed_pit_rad, float target_speed_rad_s, float accel_rad_s2,
                    int cycles, float current_yaw_rad, float half_amp_rad = 0.8f)
  {
    Reset();
    pit_center = std::clamp(fixed_pit_rad, pit_lo, pit_hi);
    speed = std::fabs(target_speed_rad_s);
    accel = std::max(0.1f, std::fabs(accel_rad_s2));
    cycles_left = std::max(1, cycles);
    yaw_origin = current_yaw_rad;
    yaw_amp = std::max(0.1f, std::fabs(half_amp_rad));
    dir = 1.0f;
    kind = Kind::YAW_TRAP;
  }

  void StartPitchTrap(float target_speed_rad_s, float accel_rad_s2, int cycles,
                      float lo_rad, float hi_rad)
  {
    StartPitchSweep(target_speed_rad_s, cycles, lo_rad, hi_rad);
    accel = accel_rad_s2;
    kind = Kind::PITCH_TRAP;
  }
};

inline bool StepTrapezoid(IdentState& s, float dt, float endpoint, float& target)
{
  const float remaining = std::max(0.0f, s.dir * (endpoint - target));
  const float speed_goal = std::min(s.speed, std::sqrt(2.0f * s.accel * remaining));
  s.traverse_speed += std::clamp(speed_goal - s.traverse_speed, -s.accel * dt, s.accel * dt);
  const float step = s.traverse_speed * dt;
  if (step < remaining)
  {
    target += s.dir * step;
    return true;
  }
  target = endpoint;
  s.traverse_speed = 0.0f;
  if (s.dir < 0.0f && --s.cycles_left <= 0)
  {
    s.kind = IdentState::Kind::IDLE;
    return false;
  }
  s.dir = -s.dir;
  return true;
}

/**
 * @brief 每拍（例如 1 kHz, dt = 0.001f）调用一次，更新闭环位置目标。
 *
 * @return true  当前处于有效激励段（写日志时记 active = 1）
 * @return false 当前处于 IDLE（所有周期完成或未启动）
 *
 * @note 切回 RELAX 模式时务必调用 s.Reset()。
 */
inline bool StepIdent(IdentState& s, float dt, float& target_pit, float& target_yaw)
{
  if (s.kind == IdentState::Kind::IDLE || dt <= 0.0f)
  {
    return false;
  }
  s.t += dt;

  switch (s.kind)
  {
    case IdentState::Kind::PITCH_SWEEP:
    {
      // 1) 慢速三角波往复扫 Pitch：专门剥离重力 + 库仑摩擦
      target_pit += s.dir * s.speed * dt;
      if (target_pit >= s.pit_hi)
      {
        target_pit = s.pit_hi;
        s.dir = -1.0f;
      }
      else if (target_pit <= s.pit_lo)
      {
        target_pit = s.pit_lo;
        s.dir = 1.0f;
        if (--s.cycles_left <= 0)
        {
          s.kind = IdentState::Kind::IDLE;
          return false;
        }
      }
      return true;
    }

    case IdentState::Kind::PITCH_SINE:
    {
      // 2) 多频正弦扫 Pitch：专门辨识 j_pit 与阻尼/摩擦
      constexpr float kTwoPi = 6.283185307f;
      const float w = kTwoPi * s.freq_hz;
      target_pit = std::clamp(s.pit_center + s.amp * std::sin(w * s.t), s.pit_lo, s.pit_hi);
      if (s.t >= static_cast<float>(s.cycles_left) / s.freq_hz)
      {
        s.kind = IdentState::Kind::IDLE;
        return false;
      }
      return true;
    }

    case IdentState::Kind::YAW_TRAP:
    {
      // 3) 固定 Pitch 角，Yaw 梯形速度往复：覆盖匀速段(摩擦) + 加减速段(惯量)
      target_pit = std::clamp(s.pit_center, s.pit_lo, s.pit_hi);
      return StepTrapezoid(s, dt, s.yaw_origin + s.dir * s.yaw_amp, target_yaw);
    }

    case IdentState::Kind::PITCH_TRAP:
      return StepTrapezoid(s, dt, s.dir > 0.0f ? s.pit_hi : s.pit_lo, target_pit);

    default:
      return false;
  }
}

}  // namespace gimbal_ident

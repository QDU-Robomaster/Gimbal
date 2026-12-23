#pragma once

#include <cstdint>

#include "libxr_def.hpp"

#define UI_GIMBAL_LAYER 3

/// 云台最大角速度输入 (rad/s)
/// Maximum angular-velocity input of the gimbal (rad/s)
static constexpr float GIMBAL_MAX_SPEED = static_cast<float>(LibXR::TWO_PI) * 2.0f;

/**
 * @brief 云台模式事件。
 *        Gimbal mode events.
 */
enum class GimbalEvent : uint8_t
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

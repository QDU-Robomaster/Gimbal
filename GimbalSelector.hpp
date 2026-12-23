#pragma once

#include <type_traits>

#include "Gimbal_LQR.hpp"
#include "Gimbal_PID.hpp"
#include "Gimbal_SMC.hpp"

enum class GimbalYawAlgorithm { PID, LQR, EISMC };

struct GimbalControllerParams
{
  Gimbal_PID::Param pid;
  Gimbal_LQR::Param lqr;
  Gimbal_LQR::Gains lqr_gains;
  Gimbal_SMC::Param smc;
  Gimbal_SMC::Gains smc_gains;
};

template <GimbalYawAlgorithm ALGORITHM>
class GimbalSelector
{
  static_assert(ALGORITHM == GimbalYawAlgorithm::PID ||
                ALGORITHM == GimbalYawAlgorithm::LQR ||
                ALGORITHM == GimbalYawAlgorithm::EISMC);

 public:
  GimbalSelector(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
                 const GimbalControllerParams& params)
      : controller_(Create(cmd, motor_pit, motor_yaw, referee, params))
  {
  }

  LibXR::Event& GetEvent() { return controller_.GetEvent(); }

 private:
  using Controller = std::conditional_t<ALGORITHM == GimbalYawAlgorithm::PID, Gimbal_PID,
      std::conditional_t<ALGORITHM == GimbalYawAlgorithm::LQR, Gimbal_LQR, Gimbal_SMC>>;

  static Controller Create(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Referee* referee,
                           const GimbalControllerParams& params)
  {
    if constexpr (ALGORITHM == GimbalYawAlgorithm::PID)
    {
      return Controller(cmd, motor_pit, motor_yaw, referee, params.pid);
    }
    else if constexpr (ALGORITHM == GimbalYawAlgorithm::LQR)
    {
      return Controller(cmd, motor_pit, motor_yaw, referee, params.lqr, params.lqr_gains);
    }
    else
    {
      return Controller(cmd, motor_pit, motor_yaw, referee, params.smc, params.smc_gains);
    }
  }

  Controller controller_;
};

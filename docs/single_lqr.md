# 单轴 LQR 调参 / Single-axis LQR tuning

[Gimbal_LQR.hpp](../Gimbal_LQR.hpp) 的 yaw 反馈由角度误差和角速度误差计算，两者均为同一坐标系下的目标减实测。The yaw feedback in `Gimbal_LQR.hpp` uses the angle and angular-velocity errors, both expressed as reference minus measurement in the same frame.

## 模型与参数 / Model and parameters

用于设计的模型为 `J * q_ddot + b * q_dot = torque`。在实际装配条件下用 [SysID](https://github.com/QDU-Robomaster/SysID) 辨识 `J` (kg·m²)、`b` (N·m·s/rad) 和库仑摩擦 `Fc` (N·m)。

The design model is `J * q_ddot + b * q_dot = torque`. Use SysID on the assembled mechanism to estimate inertia, viscous damping, and Coulomb friction.

在 MATLAB 中打开 [design_single_lqr.m](../tools/design_single_lqr.m)，用实测的 `J`、`b` 替换示例值，将 `Ts` 设为实际控制周期，再调 `Q`、`R`。脚本使用零阶保持离散化和 `dlqr`，检查名义闭环极点，并输出 `k_theta`、`k_omega`。将它们填到 `Gimbal_LQR` 构造参数 `yaw_lqr`。

Run the script with MATLAB and Control System Toolbox. Substitute the measured `J`, `b`, and sample period `Ts`, choose `Q` and `R`, then pass the reported gains as the `yaw_lqr` argument to `Gimbal_LQR`.

## 反馈力矩 / Feedback torque

```cpp
#include "Gimbal_LQR.hpp"

const Gimbal_LQR::Gains gains{.k_theta = K_theta, .k_omega = K_omega};
const float feedback = gains.CalculateFeedback(angle_error, omega_error);
```

角度、角速度误差分别用 rad、rad/s，反馈力矩用 N·m。固定角度目标的参考角速度为 0。实际控制由 `Gimbal_LQR` 将前馈与可选 LESO 补偿加到反馈力矩。

The inputs are in rad and rad/s and the feedback torque is in N·m. For a fixed angle target the reference angular velocity is zero. The controller adds feedforward and optional LESO compensation before sending the torque command.

## 验证 / Validation

用支持 C++20 的主机编译器构建 [test_single_lqr.cpp](../tests/test_single_lqr.cpp)，加入本仓库根目录和 LibXR、CMD、Motor 的头文件路径。测试直接调用 `Gimbal_LQR::Gains::CalculateFeedback`，不创建控制线程或电机对象。

Build the test with a C++20 host compiler using this repository and the LibXR, CMD, and Motor include paths. It checks the production feedback calculation, including gain order and torque sign, and runs delayed and noisy model simulations.

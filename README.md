# Gimbal

一个 XRobot 实例、一条控制线程。先选机械构型，再选控制方式。Pitch 使用 LibXR 串级 PID。

| type | motor_yaw | 构造参数 motor_extra | Yaw 控制 |
| --- | --- | --- | --- |
| `Gimbal::Type::NORMAL` | Yaw | `nullptr` | PID / LQR / SMC |
| `Gimbal::Type::FOLD` | Yaw | `'&motor_fold'` | 同普通云台，固定 1 ms |
| `Gimbal::Type::DOUBLE_YAW` | 小 Yaw | `'&motor_yaw_big'` | 双轴 LQR，忽略单轴选择器 |

`Gimbal.hpp` 负责事件、命令、线程和电机收发。[折叠机构](FoldGimbal.hpp)和[双轴协调](DoubleYaw.hpp)复用入口。[control](control) 集中存放 LQR、前馈和 ESO。PID 直接使用 BSP 的 LibXR，SMC 需要工程提供支持 `EISMC(const Param&)` 的 [EISMC.hpp](https://github.com/QDU-Robomaster/Gimbal/blob/f6343024092beda665a888bf5be4cbebb824d634/EISMC.hpp)。旧版需要 hw/app 的接口不兼容。未安装时省略 smc 区块，PID、LQR 仍可用。

## YAML 选择

在原有 args 的 param 之后追加下面六项。原 PID 参数保留在 param.pid_yaw_angle 和 param.pid_yaw_omega。只需改 .controller 这一行，重新生成、编译和烧录。可选值为 Gimbal::YawController::PID、Gimbal::YawController::LQR、Gimbal::YawController::SMC。没有滑模库时删掉 .smc 行，保留右花括号。以下增益只演示格式。

```yaml
      - type: Gimbal::Type::NORMAL
      - motor_extra: nullptr
      - yaw: >-
          Gimbal::YawParam{.controller = Gimbal::YawController::PID,
           .lqr = {.k_theta=1.95f,.k_omega=0.12f},
           .smc = {.K=80.f,.c1=40.f,.eta=4.f,.phi=1.5f}
          }
      - fold: '{}'
      - double_yaw: '{}'
      - period_ms: 2
```

换构型时修改 type、motor_extra 和对应的参数块。折叠构型将 fold 一项替换为下例，保留 double_yaw 为 '{}'。第三个电机须提前实例化。缺少第三电机、重复使用同一电机或普通构型误填第三电机时不启动线程。

```yaml
      - fold: >-
          (FoldGimbal::Param{.pid_fold_angle = {.k=1.f,.p=0.f},
            .pid_fold_omega = {.k=1.f,.p=0.f}, .pid_fold_velocity = {.k=1.f,.p=0.f},
            .clear_pitch=0.42f, .align_yaw=0.35f, .folded_pitch=0.07f,
            .folded_position=-2.55f, .open_position=-1.32f,.velocity_gain=0.0017f})
```

折叠 PID 示例为零，使用前须按实机配置。折叠构型沿用原分支 Pitch 欧拉角和陀螺 Y 反号，进入 `SET_MODE_FOLD` 依次避让、对正、折叠、保持。1 ms 是调度目标，反馈计算使用实测 dt。

```yaml
      - double_yaw: >-
          (DoubleYaw::Param{.lqr={.k11=-21.55665f,.k12=23.24139f,.k13=-1.02481f,
            .k14=-0.16014f,.k21=-19.51729f,.k22=0.f,.k23=-0.07595f,.k24=-0.48924f},
            .accel_gain=1.f, .accel_limit=0.1f,.small_limit=2.223f,.big_limit=10.f,.small_temp=75.f,.big_temp=90.f})
```

双轴控制和[设计脚本](tools/design_dual_yaw_lqr.m)改编自 [Kevin79111/Doubleyaw LQR](https://github.com/Kevin79111/Doubleyaw/tree/62cc6c7a24431cc53973e3dc8740d311fe6a9eec)（Apache-2.0）。四个状态依次为 IMU 实际角减目标角、小轴编码器相对 yaw_zero 的偏角、大轴电机角速度的负值、陀螺 Z 减目标角速度。大轴用负的第一行点积，小轴用第二行点积。加速度前馈使用 j_yaw 作为小轴惯量，大小轴反向叠加。默认增益及温度、力矩参数来自参考车，需按实机重新核对。两轴均就绪才输出双轴力矩。

## 单轴 Yaw 阻尼前馈

普通和折叠云台的 PID、LQR、SMC 默认使用 `yaw_k * (目标角速度 - 估算底盘角速度)`。PID 的目标角速度为位置环输出加命令角速度，LQR 和 SMC 使用命令角速度加 `yaw.ff.error_gain * 角度误差`。大小 Yaw 沿用双轴 LQR。

底盘角速度由 IMU 的 Yaw 角速度减去电机相对角速度后低通得到。请确认两者正方向一致。滤波时间常数 `yaw.ff.base_tau` 默认 0.05 s，沿用旧约定，设为 0 时直接使用目标角速度。若 `yaw_k` 为 0，阻尼力矩也为 0。旧配置中如有 `reference_damping`，请删除该字段。

## 迁移

原 dev 普通 Gimbal 配置省略新字段时默认串级 PID 和 2 ms。旧 Gimbal_PID、Gimbal_LQR、Gimbal_SMC 独立入口统一改为 Gimbal，yaw_lqr 对应 yaw.lqr，yaw_eso 对应 yaw.eso，yaw_fc 对应 yaw.ff.fc。原单轴惯量和阻尼仍使用 j_yaw 和 yaw_k。参考[单轴 LQR](docs/single_lqr.md)。

## 1. 反馈与限位

After each feedback refresh, Gimbal publishes the yaw and pitch motor angles relative to their zero points (see Topic in section 4).

The pitch mechanical limit is given by `pit_max_angle` and `pit_min_angle`, the upper and lower bounds of the pitch motor `abs_angle`; limiting is disabled when both are 0. Gimbal converts the limits to an Euler angle range and clamps the pitch target with it; `reverse_flag` gives the direction relationship between the motor angle and the Euler angle.

## 2. 模式与目标解析 / Modes and Target Resolution

`GetEvent()` 返回的 `LibXR::Event` 注册了全局枚举 `GimbalEvent` 的四个值：`SET_MODE_RELAX`、`SET_MODE_COMMON`、`SET_MODE_AUTOPATROL`、`SET_MODE_LOW_SENSITIVITY`。激活对应的事件 ID 即切换模式，通常由 `EventBinder` 把遥控器事件绑定到这些 ID。CMD 的 `CMD_EVENT_START_CTRL` 与 `CMD_EVENT_LOST_CTRL` 都切换到 `SET_MODE_RELAX`。

- `SET_MODE_RELAX`：失能电机，目标清零，PID 复位；运行期间两轴电机 `Relax()`。
- 其他模式：切入时以当前姿态为目标并复位 PID；`SET_MODE_COMMON` 与 `SET_MODE_LOW_SENSITIVITY` 之间切换时保持当前目标与 PID 状态。

目标由 CMD 的控制模式决定：

- 操作员控制（`CMD_OP_CTRL`）：`gimbal_cmd` 的 yaw / pit 作为角速度输入，积分为目标角，最大 4π rad/s；`SET_MODE_LOW_SENSITIVITY` 下乘以 0.1。
- 自动控制且 `cmd.GetAIGimbalStatus()` 为真：直接使用 `gimbal_cmd` 的目标角及其一阶、二阶导数，导数作为前馈。
- 自动控制且 `cmd.GetAIGimbalStatus()` 为假：`SET_MODE_AUTOPATROL` 下 yaw 目标以 1 rad/s 匀速增加，pitch 目标按 `patrol_range` 与 `patrol_omega` 周期性摆动；其他模式按摇杆输入积分，yaw 方向取反。

`GetEvent()` returns a `LibXR::Event` on which the four values of the global enum `GimbalEvent` are registered: `SET_MODE_RELAX`, `SET_MODE_COMMON`, `SET_MODE_AUTOPATROL` and `SET_MODE_LOW_SENSITIVITY`. Activating the corresponding event ID switches the mode; an `EventBinder` usually binds remote-controller events to these IDs. The CMD events `CMD_EVENT_START_CTRL` and `CMD_EVENT_LOST_CTRL` both switch to `SET_MODE_RELAX`.

- `SET_MODE_RELAX`: disables the motors, clears the targets and resets the PIDs; while it is active both axis motors are `Relax()`ed.
- Other modes: on entry, the current attitude becomes the target and the PIDs are reset; switching between `SET_MODE_COMMON` and `SET_MODE_LOW_SENSITIVITY` keeps the current target and PID state.

The target depends on the CMD control mode:

- Operator control (`CMD_OP_CTRL`): the yaw / pit of `gimbal_cmd` are angular-velocity inputs integrated into the target angles, at most 4π rad/s; multiplied by 0.1 in `SET_MODE_LOW_SENSITIVITY`.
- Automatic control with `cmd.GetAIGimbalStatus()` true: the target angles of `gimbal_cmd` are used directly, together with their first and second derivatives as feedforward.
- Automatic control with `cmd.GetAIGimbalStatus()` false: in `SET_MODE_AUTOPATROL` the yaw target increases at a constant 1 rad/s and the pitch target oscillates periodically according to `patrol_range` and `patrol_omega`; in the other modes the stick input is integrated, with the yaw direction inverted.

## 3. 构造接口 / Constructor

```cpp
Gimbal(CMD& cmd,
       Motor& motor_pit,
       Motor& motor_yaw,
       Referee* referee,
       const Param& param = {...});  // 节选 / excerpt
```

依赖：

- `cmd`：`CMD` 实例，提供云台命令、控制模式与 CMD 事件。
- `motor_pit`、`motor_yaw`：`Motor`，pitch 与 yaw 电机，例如 `DMMotor` 实例。
- `referee`：`Referee*`，Referee 实例的指针，可为 `nullptr`。

配置参数（`Param`；PID 为 `LibXR::PID<float>::Param`，字段为 `k, p, i, d, i_limit, out_limit, cycle`）：

- `task_stack_depth`：线程栈深，默认 2048。
- `pid_yaw_angle`、`pid_yaw_omega`：yaw 角度环与角速度环，默认各项为 0（包括 `k`），`cycle = true`。
- `pid_pit_angle`、`pid_pit_omega`：pitch 角度环与角速度环，默认各项为 0（包括 `k`），`cycle = false`。
- `pit_max_angle`、`pit_min_angle`：pitch 电机角度上下限，单位 rad，默认 0（不限位）。
- `pit_lc`：pitch 质心距离（m，水平向上为正）乘以 pitch 质心重力（N），用于重力补偿，默认 0。
- `pit_theta`：pitch 质心与重力轴线的夹角，单位 rad，默认 0。
- `yaw_k`：yaw 阻尼系数，默认 0。
- `j_pit`、`j_yaw`：pitch 与 yaw 的转动惯量，单位 kg·m²，用于前馈，默认 0。
- `pit_zero`、`yaw_zero`：pitch 与 yaw 电机零点，单位 rad，默认 0。
- `patrol_range`、`patrol_omega`：自动巡逻的 pitch 摆动幅度与角频率，默认 0。
- `reverse_flag`：pitch 电机角与欧拉角同向时为 `true`，默认 `false`。
- `thread_priority`：线程优先级，默认 `LibXR::Thread::Priority::MEDIUM`。
- `euler_topic_name`：订阅的姿态 Topic 名称，默认 `"ahrs_euler"`。
- `gyro_topic_name`：订阅的角速度 Topic 名称，默认 `"bmi088_gyro"`。
- `gimbal_cmd_topic_name`：订阅的云台命令 Topic 名称，默认 `"gimbal_cmd"`。

Dependencies:

- `cmd`: the `CMD` instance, providing the gimbal command, the control mode and the CMD events.
- `motor_pit`, `motor_yaw`: `Motor` objects for the pitch and yaw motors, for example `DMMotor` instances.
- `referee`: `Referee*`, a pointer to a Referee instance; may be `nullptr`.

Configuration parameters (`Param`; the PIDs are `LibXR::PID<float>::Param` with fields `k, p, i, d, i_limit, out_limit, cycle`):

- `task_stack_depth`: thread stack depth, default 2048.
- `pid_yaw_angle`, `pid_yaw_omega`: yaw angle loop and angular-velocity loop, all terms default to 0 (including `k`), `cycle = true`.
- `pid_pit_angle`, `pid_pit_omega`: pitch angle loop and angular-velocity loop, all terms default to 0 (including `k`), `cycle = false`.
- `pit_max_angle`, `pit_min_angle`: upper and lower bounds of the pitch motor angle in rad, default 0 (limiting disabled).
- `pit_lc`: pitch center-of-mass distance (m, positive upward from the horizontal) multiplied by the pitch center-of-mass weight (N), used for gravity compensation, default 0.
- `pit_theta`: angle between the pitch center of mass and the gravity axis in rad, default 0.
- `yaw_k`: yaw damping coefficient, default 0.
- `j_pit`, `j_yaw`: pitch and yaw moments of inertia in kg·m², used for feedforward, default 0.
- `pit_zero`, `yaw_zero`: pitch and yaw motor zero points in rad, default 0.
- `patrol_range`, `patrol_omega`: pitch oscillation amplitude and angular frequency of the automatic patrol, default 0.
- `reverse_flag`: `true` when the pitch motor angle and the Euler angle have the same direction, default `false`.
- `thread_priority`: thread priority, default `LibXR::Thread::Priority::MEDIUM`.
- `euler_topic_name`: name of the subscribed attitude Topic, default `"ahrs_euler"`.
- `gyro_topic_name`: name of the subscribed angular-velocity Topic, default `"bmi088_gyro"`.
- `gimbal_cmd_topic_name`: name of the subscribed gimbal command Topic, default `"gimbal_cmd"`.

## 4. Topic

| Topic | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `param.gimbal_cmd_topic_name`（默认 `gimbal_cmd`） | 订阅 | `CMD::GimbalCMD` | CMD 发布的云台命令 |
| `param.euler_topic_name`（默认 `ahrs_euler`） | 订阅 | `LibXR::EulerAngle<float>` | 云台 IMU 姿态（FLU 欧拉角） |
| `param.gyro_topic_name`（默认 `bmi088_gyro`） | 订阅 | `Eigen::Matrix<float, 3, 1>` | 云台 IMU 角速度（FLU 坐标系） |
| `yawmotor_angle` | 发布 | `float` | yaw 电机 `abs_angle - yaw_zero`，单位 rad，供底盘跟随使用 |
| `pitchmotor_angle` | 发布 | `float` | pitch 电机 `abs_angle - pit_zero`，单位 rad |

订阅的 Topic 名称与发布方实例使用的名称相同：`gimbal_cmd_topic_name` 与 CMD 的 `gimbal_cmd_topic_name` 相同，`euler_topic_name` 与 `gyro_topic_name` 与 BSP 中 IMU 和姿态解算实例发布的名称相同。

| Topic | Direction | Type | Meaning |
| --- | --- | --- | --- |
| `param.gimbal_cmd_topic_name` (default `gimbal_cmd`) | Subscribe | `CMD::GimbalCMD` | Gimbal command published by CMD |
| `param.euler_topic_name` (default `ahrs_euler`) | Subscribe | `LibXR::EulerAngle<float>` | Gimbal IMU attitude (FLU Euler angles) |
| `param.gyro_topic_name` (default `bmi088_gyro`) | Subscribe | `Eigen::Matrix<float, 3, 1>` | Gimbal IMU angular velocity (FLU frame) |
| `yawmotor_angle` | Publish | `float` | Yaw motor `abs_angle - yaw_zero` in rad, used by the chassis follow |
| `pitchmotor_angle` | Publish | `float` | Pitch motor `abs_angle - pit_zero` in rad |

The subscribed Topic names match the names used by the publishing instances: `gimbal_cmd_topic_name` matches the `gimbal_cmd_topic_name` of CMD, and `euler_topic_name` and `gyro_topic_name` match the names published by the IMU and attitude instances in the BSP.

## 5. 配置示例 / Configuration Example

`xrobot instance add QDU-Robomaster/Gimbal` 写入的实例，依赖填写为其他模块实例的 id，参数取自 bsp-dev-c 的 `User/RobotConfig/omni_infantry_3.yaml`：

An instance written by `xrobot instance add QDU-Robomaster/Gimbal`, with the dependencies set to the ids of other Module instances and the parameters taken from `User/RobotConfig/omni_infantry_3.yaml` of bsp-dev-c:

```yaml
modules:
  - module: QDU-Robomaster/Gimbal
    id: gimbal
    args:
      - cmd: cmd
      - motor_pit: motor_pit
      - motor_yaw: motor_yaw
      - referee: '&referee'
      - param:
          task_stack_depth: 1536
          pid_yaw_angle: '{.k = 1.0f, .p = 14.0f, .i = 0.0f, .d = 0.0f, .i_limit = 0.0f, .out_limit = 0.0f, .cycle = true}'
          pid_yaw_omega: '{.k = 1.0f, .p = 4.8f, .i = 0.0f, .d = 0.0f, .i_limit = 0.0f, .out_limit = 0.0f, .cycle = false}'
          pid_pit_angle: '{.k = 1.0f, .p = 13.5f, .i = 0.0f, .d = 0.0f, .i_limit = 0.0f, .out_limit = 0.0f, .cycle = true}'
          pid_pit_omega: '{.k = 1.0f, .p = 3.58f, .i = 0.0f, .d = 0.01f, .i_limit = 0.0f, .out_limit = 0.0f, .cycle = false}'
          pit_max_angle: 0.16f
          pit_min_angle: 5.75f
          pit_lc: 0.0f
          pit_theta: 0.0f
          yaw_k: 0.0f
          j_pit: 0.005f
          j_yaw: 0.03f
          pit_zero: 5.75f
          yaw_zero: 2.8879559f
          patrol_range: 0.0f
          patrol_omega: 0.0f
          reverse_flag: true
          thread_priority: LibXR::Thread::Priority::HIGH
          euler_topic_name: '"gimbal_euler"'
          gyro_topic_name: '"gimbal_gyro"'
          gimbal_cmd_topic_name: '"gimbal_cmd"'
      - type: Gimbal::Type::NORMAL
      - motor_extra: nullptr
      - yaw: '{}'
      - fold: '{}'
      - double_yaw: '{}'
      - period_ms: 2
```

`cmd` 取自 `QDU-Robomaster/CMD` 实例，`motor_pit` 与 `motor_yaw` 取自实现 `Motor` 接口的电机实例（该配置中分别为 `QDU-Robomaster/RMMotor` 与 `QDU-Robomaster/DMMotor` 实例），它们须在本实例之前列出。`referee` 填 `nullptr`，或填 `QDU-Robomaster/Referee` 实例；指针依赖写成 `'&id'`。

`cmd` is taken from a `QDU-Robomaster/CMD` instance, and `motor_pit` and `motor_yaw` from motor instances implementing the `Motor` interface (a `QDU-Robomaster/RMMotor` and a `QDU-Robomaster/DMMotor` instance in that configuration); they are listed before this instance. `referee` is `nullptr` or a `QDU-Robomaster/Referee` instance; pointer dependencies are written as `'&id'`.

## 6. 依赖与硬件 / Dependencies and Hardware

依赖：

- `QDU-Robomaster/CMD`：云台命令、控制模式与 CMD 事件。
- `QDU-Robomaster/Motor`：pitch 与 yaw 电机的接口。
- `QDU-Robomaster/Referee`：`referee` 参数的类型。
- LibXR。

硬件：pitch 与 yaw 两个实现 `Motor` 接口的电机，以及发布欧拉角和角速度 Topic 的云台 IMU 与姿态解算。

Dependencies:

- `QDU-Robomaster/CMD`: gimbal command, control mode and CMD events.
- `QDU-Robomaster/Motor`: interface of the pitch and yaw motors.
- `QDU-Robomaster/Referee`: type of the `referee` parameter.
- LibXR.

Hardware: pitch and yaw motors implementing the `Motor` interface, and a gimbal IMU with attitude estimation that publishes the Euler angle and angular velocity Topics.

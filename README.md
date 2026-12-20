# DMMotor

达妙（DM）电机 CAN 驱动模块，支持 MIT、位置速度（PV）、速度（V）和位置速度力矩（PVT）四种协议 / CAN driver for Damiao (DM) motors supporting MIT, position–velocity (PV), velocity (V) and position–velocity–torque (PVT) control

## 1. 模块作用 / Purpose

`DMMotor` 封装达妙 CAN 协议并实现 `Motor` 抽象接口。每个实例对应一台电机。构造时，驱动在 `can_bus` 上注册标准帧回调，只接收 ID 为 `feedback_id` 的反馈帧。回调通过 LibXR 的 `LatestSnapshot` 保留最新一帧。

控制线程调用 `Update()` 解码反馈，再通过 `GetFeedback()` 读取结果。`position` 为位置（rad），`abs_angle` 为归一化到单圈的角度。`omega` 为角速度（rad/s），`velocity` 为换算后的转速（rpm）。`torque` 为力矩（N·m），`temp` 取两路温度的较大值。`state` 和 `error_id` 分别取首字节的高 4 位和低 4 位。

`Update()` 在没有新帧或解码成功时返回 `OK`，在反馈帧不足 8 字节时返回 `SIZE_ERR`。`GetLastOnlineTime()` 记录最近一次成功解码的时间。`IsOnline()` 在首次成功解码前返回 `false`，默认超时时间为 100 ms。

四种协议统一通过 `motor.Control(cmd)` 下发命令，发送 ID 为 `control_id`。报文格式由实例的 `control_type` 和命令的 `MotorCmd::mode` 共同决定。

| `MotorCmd::mode` | `ControlType` | 行为 |
| --- | --- | --- |
| `MODE_MIT` | `MIT` | 发送 `position`、`velocity`、`kp`、`kd` 和前馈力矩 `torque` |
| `MODE_TORQUE` | `MIT` | 只使用 `torque`，位置、速度、刚度和阻尼均按 0 编码 |
| `MODE_POSITION` | `PV` | 发送目标位置 `position` 和带方向的速度 `velocity`，均为 `float` |
| `MODE_POSITION` | `PVT` | 发送目标位置 `position`，取 `velocity` 和 `torque` 的绝对值作为速度和力矩上限 |
| `MODE_VELOCITY` | `V` | 发送目标速度 `velocity`（`float`） |
| `MODE_CURRENT` | — | 不发帧，发送状态为 `NOT_SUPPORT` |

命令中的 `velocity` 使用 rad/s，与反馈中的 `omega` 单位相同。`reduction_ratio` 不参与计算。`Control()` 返回 `void`，可通过 `GetLastTxStatus()` 查看发送结果。若命令模式与实例协议不匹配，驱动不发帧，发送状态为 `STATE_ERR`。

`Enable()`、`Disable()`、`ClearError()` 和 `SaveZeroPoint()` 分别发送使能（`0xFC`）、失能（`0xFD`）、清错（`0xFB`）和保存零点（`0xFE`）命令。`Relax()` 等同于 `Disable()`。

`GetAngle()`、`GetOmega()` 和 `GetTorque()` 分别读取最近一次解码的 `position`、`omega` 和 `torque`。

`DMMotor` implements the `Motor` interface for the Damiao CAN protocol. Each instance controls one motor. The constructor registers a standard CAN frame callback on `can_bus` for the configured `feedback_id`. The callback stores only the latest frame in LibXR’s `LatestSnapshot`.

The control thread calls `Update()` to decode the frame and `GetFeedback()` to read the result. `position` is the angle in radians and `abs_angle` wraps it to one revolution. `omega` is angular velocity in rad/s and `velocity` is the same speed in rpm. `torque` is in N·m. `temp` is the higher of the two temperature readings. `state` and `error_id` come from the high and low four bits of the first byte, respectively.

`Update()` returns `OK` when no new frame is available or decoding succeeds. A frame shorter than 8 bytes yields `SIZE_ERR`. Only a successful decode updates the timestamp returned by `GetLastOnlineTime()`. `IsOnline()` returns `false` until the first valid frame is decoded. Its default timeout is 100 ms.

All four protocols use `motor.Control(cmd)` to send commands with ID `control_id`. The instance’s `control_type` and the command’s `MotorCmd::mode` determine the frame format.

| `MotorCmd::mode` | `ControlType` | Behavior |
| --- | --- | --- |
| `MODE_MIT` | `MIT` | Sends `position`, `velocity`, `kp`, `kd` and feedforward `torque` |
| `MODE_TORQUE` | `MIT` | Uses only `torque` and encodes zero position, velocity, stiffness and damping |
| `MODE_POSITION` | `PV` | Sends target `position` and signed `velocity` as two `float` values |
| `MODE_POSITION` | `PVT` | Sends target `position` and uses the magnitudes of `velocity` and `torque` as limits |
| `MODE_VELOCITY` | `V` | Sends target `velocity` as a single `float` |
| `MODE_CURRENT` | — | Sends no frame and sets the transmit status to `NOT_SUPPORT` |

Command `velocity` uses rad/s, the same unit as feedback `omega`. The driver ignores `reduction_ratio`. `Control()` returns `void`. Read `GetLastTxStatus()` for the result. If the command mode does not match the configured protocol, the driver sends no frame and sets the status to `STATE_ERR`.

`Enable()`, `Disable()`, `ClearError()` and `SaveZeroPoint()` send the special commands for enable (`0xFC`), disable (`0xFD`), clear error (`0xFB`) and save zero point (`0xFE`), respectively. `Relax()` calls `Disable()`.

`GetAngle()`, `GetOmega()` and `GetTorque()` return the most recently decoded `position`, `omega` and `torque`, respectively.

## 2. 型号量程 / Model Ranges

每台电机通过 `Param::limits`（`DMMotor::LimitParam`）单独配置量程。位置、速度和力矩范围应与达妙上位机中的 `PMAX`、`VMAX`、`TMAX` 一致。四种协议共用这三组范围解码反馈。发送 MIT 命令时，驱动先按配置的五组范围限幅，再编码。下表取自第 5 节的 `motor_yaw1` 实例。

| 物理量 | 下限字段 | 上限字段 | 示例范围 |
| --- | --- | --- | --- |
| 位置（rad） | `p_min` | `p_max` | −3.1415926 ～ 3.1415926 |
| 速度（rad/s） | `v_min` | `v_max` | −45 ～ 45 |
| 刚度 | `kp_min` | `kp_max` | 0 ～ 500 |
| 阻尼 | `kd_min` | `kd_max` | 0 ～ 5 |
| 力矩（N·m） | `t_min` | `t_max` | −54 ～ 54 |

Each motor has its own ranges in `Param::limits` (`DMMotor::LimitParam`). Match the position, velocity and torque ranges to `PMAX`, `VMAX` and `TMAX` in the Damiao configuration tool. All four protocols use these three ranges to decode feedback. For MIT commands, the driver clamps all five quantities to their configured ranges before encoding them. The values below come from the `motor_yaw1` example in Section 5.

| Quantity | Lower bound | Upper bound | Example range |
| --- | --- | --- | --- |
| Position (rad) | `p_min` | `p_max` | −3.1415926 to 3.1415926 |
| Velocity (rad/s) | `v_min` | `v_max` | −45 to 45 |
| Stiffness | `kp_min` | `kp_max` | 0 to 500 |
| Damping | `kd_min` | `kd_max` | 0 to 5 |
| Torque (N·m) | `t_min` | `t_max` | −54 to 54 |

## 3. 构造接口 / Constructor

```cpp
DMMotor(LibXR::CAN& can_bus, const Param& param);
```

`can_bus` 是电机所在的 CAN 总线，由 BSP 通过 `XR_REGISTER` 注册。`param` 为必填的 `DMMotor::Param`，包含以下字段。

- `motor_name` 为电机名称，供 `GetName()` 读取。
- `control_id` 为当前协议的完整发送 ID，包含该协议所需的偏移量。
- `feedback_id` 为上位机配置的反馈 ID（`MST_ID`），独立于 `control_id`。
- `reverse` 为 `true` 时，命令和反馈中的位置、速度和力矩取反。PVT 的速度和力矩上限保持不变。
- `control_type` 取 `DMMotor::ControlType` 中的 `MIT`、`PV`、`V` 或 `PVT`，须与电机当前协议一致。
- `limits` 指定第 2 节中的五组上下限。

`DMMotor::IsParamValid(param)` 检查 `motor_name` 指针非空、两个 ID 均在 `0x000` 到 `0x7FF` 之间，且每组下限小于上限。

`can_bus` is the motor’s CAN bus, registered by the BSP with `XR_REGISTER`. The required `param` argument is a `DMMotor::Param` with the following fields.

- `motor_name` is the name returned by `GetName()`.
- `control_id` is the complete transmit ID, including any offset required by the protocol.
- `feedback_id` is the feedback ID (`MST_ID`) configured independently of `control_id` in the Damiao tool.
- `reverse` negates position, velocity and torque in commands and feedback when set to `true`. PVT velocity and torque limits retain their magnitudes.
- `control_type` selects `MIT`, `PV`, `V` or `PVT` from `DMMotor::ControlType` and must match the motor’s active protocol.
- `limits` sets the five pairs of bounds in Section 2.

`DMMotor::IsParamValid(param)` checks that `motor_name` is a non-null pointer, both IDs fall within `0x000` to `0x7FF`, and each lower bound is less than its upper bound.

## 4. Topic

无 / None

## 5. 配置示例 / Configuration Example

以下配置取自当前 BSP 的 `User/xrobot.yaml`。`motor_yaw1` 使用 `can1` 上的 MIT 协议，控制 ID 为 `1`，反馈 ID 为 `0x11`。

This excerpt from the BSP’s `User/xrobot.yaml` configures `motor_yaw1` for MIT control on `can1` with control ID `1` and feedback ID `0x11`.

```yaml
modules:
  - module: laba-111/DMMotor
    id: motor_yaw1
    args:
      - can_bus: can1
      - param:
          motor_name: "dm_motor"
          control_id: 1
          feedback_id: 0x11
          reverse: false
          control_type: DMMotor::ControlType::MIT
          limits:
            p_min: -3.1415926
            p_max: 3.1415926
            v_min: -45.0
            v_max: 45.0
            kp_min: 0.0
            kp_max: 500.0
            kd_min: 0.0
            kd_max: 5.0
            t_min: -54.0
            t_max: 54.0
```

将电机实例列在使用它的模块之前。例如，`laba-111/Arm` 的 `arm_yaw1` 关节通过 `motor: '&motor_yaw1'` 引用该实例。这里使用 YAML 中的 `id`。

List the motor before any module that uses it. For example, the `arm_yaw1` joint in `laba-111/Arm` uses `motor: '&motor_yaw1'` to reference this instance by its YAML `id`.

## 6. 依赖与硬件 / Dependencies and Hardware

- `QDU-Robomaster/Motor` 提供本模块实现的 `Motor` 抽象接口。
- LibXR 提供 CAN 总线、`LatestSnapshot` 和 `Timebase`。

驱动通过 CAN 标准帧与达妙电机通信，收发均使用 11 位 ID。请在达妙上位机中设置控制协议、ID 和量程，并将对应值填入实例配置。修改 `control_type` 不会切换电机内部模式。

- `QDU-Robomaster/Motor` provides the `Motor` interface implemented by this module.
- LibXR provides the CAN interface, `LatestSnapshot` and `Timebase`.

The driver communicates with a Damiao motor over CAN using standard 11-bit identifiers. Set the protocol, IDs and ranges in the Damiao configuration tool, then use the same values in the instance configuration. Changing `control_type` does not switch the motor’s internal mode.

# DMMotor

达妙（DM）电机通用 CAN 驱动模块 / Generic CAN driver for Damiao (DM) motors

## 1. 模块作用 / Purpose

`DMMotor` 实现 `Motor` 接口，每个实例控制一台电机。先在达妙上位机中确认电机的控制协议、基础 `CAN_ID`、反馈 `MST_ID` 和量程，再填写实例参数。修改 `control_type` 只改变驱动的报文格式和发送 ID，不会切换电机内部模式。

Each `DMMotor` implements `Motor` for one motor. Match the protocol, base `CAN_ID`, feedback `MST_ID` and ranges to the settings in the Damiao configuration tool. Changing `control_type` selects the frame format and transmit ID in the driver. It does not switch the motor's internal mode.

### 控制 / Control

| `ControlType` | `MotorCmd::mode` | 发送 ID / TX ID | DLC | 使用的字段 / Fields used |
| --- | --- | --- | --- | --- |
| `MIT` | `MODE_MIT` | `can_id` | 8 | `position`, `velocity`, `kp`, `kd`, `torque` |
| `MIT` | `MODE_TORQUE` | `can_id` | 8 | 仅 `torque`，其余按零编码 / Only `torque`, all other fields encoded as zero |
| `PV` | `MODE_POSITION` | `0x100 + can_id` | 8 | `position`, `velocity`，两个小端浮点数 / Two little-endian floats |
| `V` | `MODE_VELOCITY` | `0x200 + can_id` | 4 | `velocity`，一个小端浮点数 / One little-endian float |
| `PVT` | `MODE_POSITION` | `0x300 + can_id` | 8 | 浮点位置、速度上限、电流上限 / Float position, speed limit and current limit |

命令中的位置、速度和力矩分别使用 rad、rad/s 和 N·m，驱动忽略 `reduction_ratio`。`reverse = true` 时，有方向的指令和反馈取反。PV、V、PVT 的浮点目标保留完整数值，支持多圈位置。PV 的速度字段以及 PVT 的速度和电流上限按幅值编码，不受 `reverse` 取反，运动方向由目标位置决定。

Commands use rad, rad/s and N·m. The driver ignores `reduction_ratio`. With `reverse = true`, signed commands and feedback change sign. PV, V and PVT preserve the full magnitude of floating-point targets, including multi-turn positions. The PV speed limit and the PVT speed and current limits are encoded as unsigned magnitudes unaffected by `reverse`; motion direction follows the position target.

`Enable()`、`Disable()`、`ClearError()`、`SaveZeroPoint()` 分别发送 `0xFC`、`0xFD`、`0xFB`、`0xFE`，与控制帧共用发送 ID。`Relax()` 等同于 `Disable()`。控制时若反馈温度超过 90 °C（V 模式为 85 °C），驱动只发送失能帧；连续过温期间只记录一次告警，温度恢复后再过温会重新告警。

`Enable()`, `Disable()`, `ClearError()` and `SaveZeroPoint()` send `0xFC`, `0xFD`, `0xFB` and `0xFE` on the same ID as control frames. `Relax()` calls `Disable()`. If the feedback temperature exceeds 90 °C (85 °C in V mode), a control request sends only a disable frame; a warning is logged once per continuous overtemperature episode and resets after the temperature returns within range.

**MIT 保留帧 / Reserved MIT frames**

`MITControl()` 和使用 `MODE_MIT` 的 `Control()` 在方向变换、限幅和量化之后检查完整报文。如果前 7 字节全为 `FF` 且末字节为 `FB`、`FC`、`FD` 或 `FE`，驱动拒绝将该帧加入 CAN 发送队列，`GetLastTxStatus()` 返回 `ARG_ERR`。例如，默认量程下 `MITControl(12.5f, 30.0f, 500.0f, 5.0f, 9.999f)` 会编码为保存零点命令，因此被拒发。显式调用上述特殊命令接口仍可正常发送。

`MITControl()` and `Control()` in `MODE_MIT` check the final payload after direction reversal, clamping and quantization. If the first seven bytes are all `FF` and the last is `FB`, `FC`, `FD` or `FE`, the driver skips the CAN queue and reports `ARG_ERR` through `GetLastTxStatus()`. With the default ranges, the example above would save the zero point. Explicit special commands still work.

`Control()` 和原有的 `MITControl(pos, vel, kp, kd, tor)` 均返回 `void`。通过 `GetLastTxStatus()` 查看最近一次命令的结果。

Both `Control()` and the original `MITControl(pos, vel, kp, kd, tor)` return `void`. Read `GetLastTxStatus()` for the outcome of the last command.

| 状态 / Status | 含义 / Meaning |
| --- | --- |
| `ARG_ERR` | 配置无效、使用的字段含 NaN 或 Inf、MIT 编码与特殊命令冲突时拒发 / Invalid configuration, nonfinite input in a used field, or a reserved MIT frame. No frame sent. |
| `STATE_ERR` | 模式不匹配时拒发，或过温时已发送失能帧 / Protocol mismatch, or a disable frame was queued due to overtemperature. |
| `NOT_SUPPORT` | 不支持 `MODE_CURRENT` 或未知模式 / Unsupported `MODE_CURRENT` or unknown mode. |
| `OK`、`FULL` 等 / Other codes | 来自 CAN 的 `AddMessage()`，包括失能帧入队失败 / CAN enqueue result, including failures to queue a disable frame. |

### 反馈 / Feedback

标准帧回调通过 LibXR 的 `LatestSnapshot` 保留最新一帧。由一个控制线程调用 `Update()` 解码，再用 `GetFeedback()` 读取。无新帧或解码成功返回 `OK`。长度不是 8 字节时返回 `SIZE_ERR`，保留上次有效反馈和时间戳。`GetLastOnlineTime()` 记录最近一次成功解码的时间，`IsOnline()` 在首次成功前返回 `false`，默认超时 100 ms。

The standard CAN callback stores only the newest frame in LibXR's `LatestSnapshot`. Call `Update()` from a single control thread, then read `GetFeedback()`. No new frame and a successful decode both return `OK`. A length other than 8 bytes returns `SIZE_ERR` and preserves the last sample and timestamp. `GetLastOnlineTime()` tracks the last successful decode. `IsOnline()` starts false and defaults to a 100 ms timeout.

| 反馈字段 / Field | 含义 / Meaning |
| --- | --- |
| `position`, `abs_angle` | 原始位置与单圈归一化角度 / Position and wrapped single-turn angle (rad) |
| `omega`, `velocity` | 角速度（rad/s）与换算转速（rpm） / Angular velocity (rad/s) and speed (rpm) |
| `torque`, `temp` | 力矩（N·m）与两路温度较大值（°C） / Torque (N·m) and higher temperature (°C) |
| `state`, `error_id` | 首字节的高、低 4 位 / High and low nibbles of the first byte |

`GetAngle()`、`GetOmega()`、`GetTor()` 分别返回 `position`、`omega`、`torque`。`GetTorque()` 与 `GetTor()` 等价。

`GetAngle()`, `GetOmega()` and `GetTor()` return `position`, `omega` and `torque` respectively. `GetTorque()` is an alias for `GetTor()`.

## 2. 协议量程 / Protocol Ranges

四种协议都用 `p_max`、`v_max`、`t_max` 解码反馈，只有 MIT 下发时按这些量程限幅。三项均须为有限正数，分别对应上位机的 `PMAX`、`VMAX`、`TMAX`。关节软限位应由上层控制器处理。

All four protocols decode feedback with `p_max`, `v_max` and `t_max`. Only MIT transmissions clamp targets to these ranges. Match the three finite positive values to `PMAX`, `VMAX` and `TMAX` in the configuration tool. Apply joint limits in the controller.

| MIT 字段 / Field | 编码范围 / Encoding range | 位数 / Bits |
| --- | --- | --- |
| 位置 / Position | `[-p_max, +p_max]` | 16 |
| 速度 / Velocity | `[-v_max, +v_max]` | 12 |
| 力矩 / Torque | `[-t_max, +t_max]` | 12 |
| 刚度 / Stiffness | `[0, 500]` | 12 |
| 阻尼 / Damping | `[0, 5]` | 12 |

**PVT 限流 / PVT current limit**

PVT 的 `pvt_max_torque` 必须填写驱动器最大相电流 `I_MAX` 对应的峰值力矩。它独立于 MIT 的 `t_max`。例如 `pvt_max_torque = 20` N·m、`torque = 5` N·m 时，`i_des = 2500`，对应 25% 的 `I_MAX`。

For PVT, set `pvt_max_torque` to the peak torque at the driver's maximum phase current `I_MAX`. This is independent of MIT `t_max`. For example, a 5 N·m limit with a 20 N·m peak gives `i_des = 2500`, or 25% of `I_MAX`.

| 字节 / Bytes | PVT 编码 / Encoding |
| --- | --- |
| 0–3 | 按方向处理的目标位置 / Signed target position (float32, little-endian) |
| 4–5 | `v_des = min(abs(velocity), 100) * 100` (uint16, little-endian) |
| 6–7 | `i_des = min(abs(torque) / pvt_max_torque, 1) * 10000` (uint16, little-endian) |

## 3. 构造接口 / Constructor

```cpp
explicit DMMotor(LibXR::CAN& can_bus, const Param& param = {});
```

`can_bus` 为 BSP 通过 `XR_REGISTER` 注册的 CAN 总线。`DMMotor::Param` 支持聚合初始化，省略的字段使用下表默认值。

`can_bus` is the CAN bus registered by the BSP with `XR_REGISTER`. `DMMotor::Param` supports aggregate initialization. Omitted fields use these defaults.

| 字段 / Field | 默认值 / Default | 说明 / Description |
| --- | --- | --- |
| `can_id` | `1` | 基础 ID，范围 `1..0xFF`，不加协议偏移 / Base ID without a mode offset |
| `feedback_id` | `0` | 0 自动取 `0x10 + can_id`，其余填写实际 `MST_ID` / Zero selects `0x10 + can_id`, otherwise use `MST_ID` (`1..0x7FF`) |
| `reverse` | `false` | 反转指令与反馈方向 / Reverse signed commands and feedback |
| `control_type` | `DMMotor::ControlType::MIT` | `MIT`, `PV`, `V`, `PVT` |
| `p_max` | `12.5f` | `PMAX` (rad) |
| `v_max` | `30.0f` | `VMAX` (rad/s) |
| `t_max` | `10.0f` | `TMAX` (N·m) |
| `pvt_max_torque` | `0.0f` | 仅 PVT 要求有限正值 / Finite positive value required for PVT only (N·m) |

可在构造前调用 `DMMotor::IsParamValid(param)`。无效实例不注册反馈、不发帧，`GetControlId()` 和 `GetFeedbackId()` 均返回 `0`。

Use `DMMotor::IsParamValid(param)` before construction. An invalid instance neither registers for feedback nor transmits frames; both `GetControlId()` and `GetFeedbackId()` return `0`.

## 4. Topic

无 / None

## 5. 配置示例 / Configuration Example

使用 `xrobot instance add QDU-Robomaster/DMMotor --id motor_pit` 添加实例，填入 BSP 注册的 `can1`。下例使用基础 ID `1`，实际发送 ID 为 `0x001`，反馈 ID 为 `0x011`。

Run `xrobot instance add QDU-Robomaster/DMMotor --id motor_pit` and fill in the registered bus `can1`. This example uses base ID `1`, transmit ID `0x001` and feedback ID `0x011`.

```yaml
modules:
  - module: QDU-Robomaster/DMMotor
    id: motor_pit
    args:
      - can_bus: can1
      - param:
          can_id: 1
          feedback_id: 0
          reverse: false
          control_type: DMMotor::ControlType::MIT
          p_max: 12.5f
          v_max: 30.0f
          t_max: 10.0f
          pvt_max_torque: 0.0f
```

XRobot 1.0.1 生成的 `DMMotorConfig::ControlType` 与 `DMMotor::ControlType` 是同一类型。将电机列在引用它的模块之前。`Motor&` 参数填写 `motor_pit`，`Motor*` 参数填写 `'&motor_pit'`。

XRobot 1.0.1 emits `DMMotorConfig::ControlType`, the same type as `DMMotor::ControlType`. List the motor before modules that use it. Pass `motor_pit` to a `Motor&` parameter and `'&motor_pit'` to a `Motor*` parameter.

## 6. 依赖与硬件 / Dependencies and Hardware

- `QDU-Robomaster/Motor` 提供电机抽象接口 / Provides the `Motor` interface.
- LibXR 提供 CAN、`LatestSnapshot`、时间基准和日志 / Provides CAN, `LatestSnapshot`, the timebase and logging.
- 硬件使用达妙电机和 11 位标准 CAN 数据帧 / Damiao motor on a CAN bus using standard 11-bit data frames.

## 7. 旧版迁移 / Breaking Changes

移除 `DMMotor::Model`、`Param::model`、型号宏和 `LSB`。**运行 `xrobot sync` 后、首次使能前，请核对量程。** 同步会为新增字段填入默认值，无法根据旧型号恢复量程。例如，DM4310 的旧位置量程为 **6.283185 rad**，新默认值为 **12.5 rad**。

The model enum, `Param::model`, model macros and `LSB` have been removed. **Check the ranges after `xrobot sync` and before enabling the motor.** Sync fills new fields with defaults and cannot recover the previous model's ranges. The DM4310 position range used to be **6.283185 rad**. The new default is **12.5 rad**.

| 旧版预设 / Previous preset | `p_max` (rad) | `v_max` (rad/s) | `t_max` (N·m) |
| --- | --- | --- | --- |
| DM4310 | 6.283185 | 30 | 10 |
| DM8009 | 12.56637 | 45 | 54 |

若使用过带 `control_id` 和 `limits` 的配置，请在同步前记录原值。将完整发送 ID 拆为 `can_id` 和 `control_type`，例如 `0x202` 对应 `2` 和 `V`。按上位机设置填写三个对称量程，PVT 另填 `pvt_max_torque`。

For configurations with `control_id` and `limits`, record the old values before syncing. Split the full transmit ID into `can_id` and `control_type`, for example `0x202` becomes `2` and `V`. Enter the three symmetric ranges from the motor settings and supply a separate `pvt_max_torque` for PVT.

## 8. 本地协议测试 / Local Protocol Tests

协议测试使用模拟 CAN 总线验证四种协议的发送 ID 与帧长、非法配置拦截、MIT 四种保留帧拒发、反向和限幅下的全部 4096 个力矩编码、增益满量程编码、PV/V/PVT 报文格式、错误码路径、反馈解码与在线状态以及过温保护。需要 C++20、LibXR（含 Eigen）和 Motor 源码，无需连接硬件。

The protocol test uses a simulated CAN bus to verify TX IDs and DLCs for all four protocols, invalid configuration rejection, rejection of all four reserved MIT frames, all 4096 torque codes with reversal and clamping, full-scale gain encoding, PV/V/PVT frame formats, error status paths, feedback decoding and online state, and overtemperature protection. The test requires C++20, LibXR with Eigen, and the Motor sources. No hardware is needed.

```sh
cmake -S tests -B /tmp/dmmotor-protocol \
  -DLIBXR_SOURCE_DIR=/path/to/LibXR \
  -DMOTOR_MODULE_DIR=/path/to/Motor
cmake --build /tmp/dmmotor-protocol
ctest --test-dir /tmp/dmmotor-protocol --output-on-failure
```

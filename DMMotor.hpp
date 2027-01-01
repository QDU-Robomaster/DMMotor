#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 达妙（DM）电机通用 CAN 驱动模块 / Generic CAN driver for Damiao (DM) motors
depends:
  - id: QDU-Robomaster/Motor
    ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>

#include "Motor.hpp"
#include "can.hpp"
#include "latest_snapshot.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "logger.hpp"
#include "timebase.hpp"

// 在构造函数的默认实参之前完成聚合类型定义，兼容 GCC、Clang 和 XRobot。
// Keep the aggregate complete before the constructor's default argument is parsed.
namespace DMMotorConfig
{
/// 电机当前使用的控制协议 / Active motor control protocol.
enum class ControlType : uint8_t
{
  MIT = 0,  ///< MIT 模式 / MIT (0x000 + CAN_ID)
  PV = 1,   ///< 位置速度模式 / Position and velocity (0x100 + CAN_ID)
  V = 2,    ///< 速度模式 / Velocity (0x200 + CAN_ID)
  PVT = 3,  ///< 力位混控模式 / Force-position control (0x300 + CAN_ID)
};

/// 单台电机的配置 / Configuration for one motor.
struct Param
{
  uint16_t can_id = 1;       ///< 基础电机 ID / Base CAN_ID (1..0xFF)
  uint16_t feedback_id = 0;  ///< 反馈 ID / MST_ID (0 => 0x10 + can_id)
  bool reverse = false;      ///< 反转指令与反馈方向 / Reverse command and feedback signs
  ControlType control_type = ControlType::MIT;  ///< 当前协议 / Active protocol
  float p_max = 12.5f;          ///< 位置量程 / Symmetric PMAX (rad)
  float v_max = 30.0f;          ///< 速度量程 / Symmetric VMAX (rad/s)
  float t_max = 10.0f;          ///< 力矩量程 / Symmetric TMAX (N·m)
  float pvt_max_torque = 0.0f;  ///< PVT 满电流峰值力矩 / Peak torque at I_MAX (N·m)
};
}  // namespace DMMotorConfig

/// 达妙电机 CAN 驱动 / Damiao CAN driver implementing the Motor interface.
class DMMotor : public Motor
{
 public:
  using ControlType = DMMotorConfig::ControlType;
  using Param = DMMotorConfig::Param;

  static constexpr float KP_MIN = 0.0f;
  static constexpr float KP_MAX = 500.0f;
  static constexpr float KD_MIN = 0.0f;
  static constexpr float KD_MAX = 5.0f;

  /// 注册标准帧反馈回调。无效配置禁止收发。
  /// Register for standard feedback frames. Invalid configurations disable all I/O.
  explicit DMMotor(LibXR::CAN& can_bus, const Param& param = {})
      : param_(param),
        can_(can_bus),
        tx_id_(IsParamValid(param) ? ComputeTxId(param.can_id, param.control_type) : 0)
  {
    if (tx_id_ == 0)
    {
      last_tx_status_ = LibXR::ErrorCode::ARG_ERR;
      return;
    }

    const uint16_t rx_id = GetFeedbackId();
    auto rx_callback = LibXR::CAN::Callback::Create(RxCallback, this);
    can_.Register(rx_callback, LibXR::CAN::Type::STANDARD,
                  LibXR::CAN::FilterMode::ID_RANGE, rx_id, rx_id);
  }

  /// 计算控制帧与特殊帧的 ID，无效时返回 0。
  /// Compute the control and special command ID. Zero indicates an invalid input.
  [[nodiscard]] static constexpr uint16_t ComputeTxId(uint16_t can_id, ControlType type)
  {
    if (can_id == 0 || can_id > 0xFF || type > ControlType::PVT)
    {
      return 0;
    }
    return static_cast<uint16_t>(can_id + (static_cast<uint16_t>(type) << 8));
  }

  /// 校验 ID、协议及各量程 / Validate IDs, protocol and full-scale values.
  [[nodiscard]] static bool IsParamValid(const Param& param)
  {
    const auto positive = [](float x) { return IsFinite(x) && x > 0.0f; };
    return ComputeTxId(param.can_id, param.control_type) != 0 &&
           param.feedback_id <= 0x7FF && positive(param.p_max) && positive(param.v_max) &&
           positive(param.t_max) &&
           (param.control_type != ControlType::PVT || positive(param.pvt_max_torque));
  }

  /// 使能电机 / Enable the motor.
  void Enable() override { SendSpecialCommand(CMD_ENABLE); }

  /// 失能电机 / Disable the motor.
  void Disable() override { SendSpecialCommand(CMD_DISABLE); }

  /// 松开电机 / Relax the motor by disabling it.
  void Relax() override { Disable(); }

  /// 清除故障 / Clear motor errors.
  void ClearError() override { SendSpecialCommand(CMD_CLEAR_ERROR); }

  /// 保存当前位置为零点 / Save the current position as the zero point.
  void SaveZeroPoint() override { SendSpecialCommand(CMD_SAVE_ZERO_POINT); }

  /// 解码最新反馈，帧长异常时保留上次有效数据。
  /// Decode the newest feedback. An invalid length leaves the last valid sample intact.
  LibXR::ErrorCode Update() override
  {
    LibXR::CAN::ClassicPack pack{};
    if (!feedback_frame_.LoadLatest(pack))
    {
      return LibXR::ErrorCode::OK;
    }
    if (pack.dlc != 8)
    {
      return LibXR::ErrorCode::SIZE_ERR;
    }

    Decode(pack);
    last_online_time_ = LibXR::Timebase::GetMicroseconds();
    has_feedback_ = true;
    return LibXR::ErrorCode::OK;
  }

  /// 最近一次有效反馈 / Most recently decoded feedback.
  const Feedback& GetFeedback() override { return feedback_; }

  /// 按已配置的协议发送命令，拒绝模式不匹配或使用非有限值的命令。
  /// Send a command using the configured protocol. Reject mismatches and nonfinite inputs.
  void Control(const MotorCmd& cmd) override
  {
    switch (cmd.mode)
    {
      case ControlMode::MODE_POSITION:
        if (param_.control_type == ControlType::PVT)
        {
          PVTControl(cmd.position, cmd.velocity, cmd.torque);
        }
        else
        {
          PosControl(cmd.position, cmd.velocity);
        }
        break;
      case ControlMode::MODE_VELOCITY:
        SpdControl(cmd.velocity);
        break;
      case ControlMode::MODE_TORQUE:
        MITControl(0.0f, 0.0f, 0.0f, 0.0f, cmd.torque);
        break;
      case ControlMode::MODE_MIT:
        MITControl(cmd.position, cmd.velocity, cmd.kp, cmd.kd, cmd.torque);
        break;
      default:
        last_tx_status_ = LibXR::ErrorCode::NOT_SUPPORT;
        break;
    }
  }

  /// 发送 MIT 位置、速度、刚度、阻尼和前馈力矩。
  /// Send MIT position (rad), velocity (rad/s), gains and feedforward torque (N·m).
  /// 编码结果与特殊命令冲突时拒发并记录 ARG_ERR。
  /// Reject encoded special commands and report ARG_ERR via GetLastTxStatus().
  void MITControl(float pos, float vel, float kp, float kd, float tor)
  {
    if (!CheckControl(ControlType::MIT, pos, vel, kp, kd, tor))
    {
      return;
    }

    const uint16_t pos_u = FloatToUint(ToMotorDirection(pos), param_.p_max, 16);
    const uint16_t vel_u = FloatToUint(ToMotorDirection(vel), param_.v_max, 12);
    const uint16_t tor_u = FloatToUint(ToMotorDirection(tor), param_.t_max, 12);
    const uint16_t kp_u = UnsignedFloatToUint(kp, KP_MAX, 12);
    const uint16_t kd_u = UnsignedFloatToUint(kd, KD_MAX, 12);

    auto pack = MakeFrame();
    pack.data[0] = static_cast<uint8_t>(pos_u >> 8);
    pack.data[1] = static_cast<uint8_t>(pos_u);
    pack.data[2] = static_cast<uint8_t>(vel_u >> 4);
    pack.data[3] = static_cast<uint8_t>(((vel_u & 0x0F) << 4) | (kp_u >> 8));
    pack.data[4] = static_cast<uint8_t>(kp_u);
    pack.data[5] = static_cast<uint8_t>(kd_u >> 4);
    pack.data[6] = static_cast<uint8_t>(((kd_u & 0x0F) << 4) | (tor_u >> 8));
    pack.data[7] = static_cast<uint8_t>(tor_u);

    // 方向、限幅和量化都可能使普通 MIT 目标编码为特殊命令。
    // Check the final payload after direction reversal, clamping and quantization.
    if (pack.data[7] >= CMD_CLEAR_ERROR && pack.data[7] <= CMD_SAVE_ZERO_POINT &&
        std::all_of(pack.data, pack.data + 7, [](uint8_t b) { return b == 0xFF; }))
    {
      last_tx_status_ = LibXR::ErrorCode::ARG_ERR;
      return;
    }
    last_tx_status_ = can_.AddMessage(pack);
  }

  /// 反馈位置 / Position (rad).
  [[nodiscard]] float GetAngle() const { return feedback_.position; }

  /// 反馈力矩 / Torque (N·m).
  [[nodiscard]] float GetTor() const { return feedback_.torque; }

  /// 反馈力矩，兼容重构版接口 / Torque (N·m), also available as GetTor().
  [[nodiscard]] float GetTorque() const { return GetTor(); }

  /// 反馈角速度 / Angular velocity (rad/s).
  [[nodiscard]] float GetOmega() const { return feedback_.omega; }

  /// 实际发送 ID / Effective transmit ID.
  [[nodiscard]] uint16_t GetControlId() const { return tx_id_; }

  /// 实际反馈 ID / Effective feedback ID.
  [[nodiscard]] uint16_t GetFeedbackId() const
  {
    if (tx_id_ == 0)
    {
      return 0;
    }
    return param_.feedback_id != 0 ? param_.feedback_id
                                   : static_cast<uint16_t>(0x10 + param_.can_id);
  }

  /// 已配置的协议 / Configured control protocol.
  [[nodiscard]] ControlType GetControlType() const { return param_.control_type; }

  /// 最近一次控制或特殊命令的状态 / Status of the last command.
  [[nodiscard]] LibXR::ErrorCode GetLastTxStatus() const { return last_tx_status_; }

  /// 最近一次成功解码的时间 / Time of the last successful decode.
  [[nodiscard]] LibXR::MicrosecondTimestamp GetLastOnlineTime() const
  {
    return last_online_time_;
  }

  /// 是否在超时时间内收到有效反馈 / Check for valid feedback within the timeout.
  [[nodiscard]] bool IsOnline(uint64_t timeout_us = 100000) const
  {
    return has_feedback_ &&
           (LibXR::Timebase::GetMicroseconds() - last_online_time_).ToMicrosecond() <=
               timeout_us;
  }

 private:
  static constexpr uint8_t CMD_CLEAR_ERROR = 0xFB;
  static constexpr uint8_t CMD_ENABLE = 0xFC;
  static constexpr uint8_t CMD_DISABLE = 0xFD;
  static constexpr uint8_t CMD_SAVE_ZERO_POINT = 0xFE;

  static bool IsFinite(float value)
  {
#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__
    // 快速数学优化可能消除 isfinite 及等价的位检查，显式读取 float32 指数位。
    // Fast math can fold both isfinite and equivalent bit tests to true.
    const volatile uint32_t raw = std::bit_cast<uint32_t>(value);
    return (raw & 0x7F800000U) != 0x7F800000U;
#else
    return std::isfinite(value);
#endif
  }

  template <typename... Values>
  bool CheckControl(ControlType expected, Values... values)
  {
    if (tx_id_ == 0 || !(IsFinite(values) && ...))
    {
      last_tx_status_ = LibXR::ErrorCode::ARG_ERR;
      return false;
    }
    if (param_.control_type != expected)
    {
      last_tx_status_ = LibXR::ErrorCode::STATE_ERR;
      return false;
    }
    // 保留既有过温阈值：V 模式 85 °C，其余模式 90 °C。
    // Keep existing thermal cutoffs: 85 C in V mode, 90 C in other modes.
    if (feedback_.temp > (expected == ControlType::V ? 85.0f : 90.0f))
    {
      Disable();
      if (!overtemp_warned_)
      {
        XR_LOG_WARN("motor %u high temperature detected",
                    static_cast<unsigned>(param_.can_id));
        overtemp_warned_ = true;
      }
      if (last_tx_status_ == LibXR::ErrorCode::OK)
      {
        last_tx_status_ = LibXR::ErrorCode::STATE_ERR;
      }
      return false;
    }
    overtemp_warned_ = false;
    return true;
  }

  LibXR::CAN::ClassicPack MakeFrame(uint8_t dlc = 8) const
  {
    return {tx_id_, LibXR::CAN::Type::STANDARD, dlc, {}};
  }

  void SendSpecialCommand(uint8_t command)
  {
    if (tx_id_ == 0)
    {
      last_tx_status_ = LibXR::ErrorCode::ARG_ERR;
      return;
    }
    auto pack = MakeFrame();
    std::fill_n(pack.data, 7, 0xFF);
    pack.data[7] = command;
    last_tx_status_ = can_.AddMessage(pack);
  }

  float ToMotorDirection(float value) const { return param_.reverse ? -value : value; }

  // 先限幅再做除法，避免后续缩放时溢出。
  // Finish the division before scaling, even when fast math allows reassociation.
  static float Normalize(float value, float max)
  {
    const float bounded = std::clamp(value, -max, max);
#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__
    const volatile float normalized = bounded / max;
    return normalized;
#else
    return bounded / max;
#endif
  }

  static uint16_t FloatToUint(float value, float max, uint8_t bits)
  {
    const float normalized = Normalize(value, max);
    const float raw_max = static_cast<float>((1U << bits) - 1U);
    return static_cast<uint16_t>((normalized + 1.0f) * 0.5f * raw_max);
  }

  static uint16_t UnsignedFloatToUint(float value, float max, uint8_t bits)
  {
    const float bounded = std::clamp(value, 0.0f, max);
#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__
    const volatile float normalized = bounded / max;
#else
    const float normalized = bounded / max;
#endif
    const float raw_max = static_cast<float>((1U << bits) - 1U);
    return static_cast<uint16_t>(normalized * raw_max);
  }

  static float UintToFloat(uint16_t value, float max, uint8_t bits)
  {
    const float raw_max = static_cast<float>((1U << bits) - 1U);
    return (2.0f * value / raw_max - 1.0f) * max;
  }

  static void WriteUint16(uint8_t* data, uint16_t value)
  {
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8);
  }

  static void WriteFloat(uint8_t* data, float value)
  {
    const uint32_t raw = std::bit_cast<uint32_t>(value);
    WriteUint16(data, static_cast<uint16_t>(raw));
    WriteUint16(data + 2, static_cast<uint16_t>(raw >> 16));
  }

  void PosControl(float pos, float vel)
  {
    if (!CheckControl(ControlType::PV, pos, vel))
    {
      return;
    }
    auto pack = MakeFrame();
    WriteFloat(pack.data, ToMotorDirection(pos));
    // PV 模式的 v_des 为最大速度幅值，方向由目标位置决定，不受 reverse 取反。
    // In PV mode, v_des is the speed-limit magnitude; direction follows the position target.
    WriteFloat(pack.data + 4, std::abs(vel));
    last_tx_status_ = can_.AddMessage(pack);
  }

  void SpdControl(float vel)
  {
    if (!CheckControl(ControlType::V, vel))
    {
      return;
    }
    auto pack = MakeFrame(4);
    WriteFloat(pack.data, ToMotorDirection(vel));
    last_tx_status_ = can_.AddMessage(pack);
  }

  void PVTControl(float pos, float vel, float tor)
  {
    if (!CheckControl(ControlType::PVT, pos, vel, tor))
    {
      return;
    }

    // PVT 的速度和电流是无符号幅值，电流以 I_MAX 为基准。
    // The unsigned speed and current limits use magnitudes. Current is relative to I_MAX.
    const auto v_des = static_cast<uint16_t>(std::min(std::abs(vel), 100.0f) * 100.0f);
    const auto i_des =
        static_cast<uint16_t>(Normalize(std::abs(tor), param_.pvt_max_torque) * 10000.0f);

    auto pack = MakeFrame();
    WriteFloat(pack.data, ToMotorDirection(pos));
    WriteUint16(pack.data + 4, v_des);
    WriteUint16(pack.data + 6, i_des);
    last_tx_status_ = can_.AddMessage(pack);
  }

  static void RxCallback(bool, DMMotor* self, const LibXR::CAN::ClassicPack& pack)
  {
    self->feedback_frame_.Store(pack);
  }

  void Decode(const LibXR::CAN::ClassicPack& pack)
  {
    const auto pos_u = static_cast<uint16_t>((pack.data[1] << 8) | pack.data[2]);
    const auto vel_u = static_cast<uint16_t>((pack.data[3] << 4) | (pack.data[4] >> 4));
    const auto tor_u = static_cast<uint16_t>(((pack.data[4] & 0x0F) << 8) | pack.data[5]);

    feedback_.error_id = pack.data[0] & 0x0F;
    feedback_.state = pack.data[0] >> 4;
    feedback_.position = ToMotorDirection(UintToFloat(pos_u, param_.p_max, 16));
    feedback_.omega = ToMotorDirection(UintToFloat(vel_u, param_.v_max, 12));
    feedback_.velocity = feedback_.omega * (60.0f / static_cast<float>(LibXR::TWO_PI));
    feedback_.torque = ToMotorDirection(UintToFloat(tor_u, param_.t_max, 12));
    feedback_.temp = static_cast<float>(std::max(pack.data[6], pack.data[7]));
    feedback_.abs_angle = feedback_.position;
  }

  const Param param_;
  LibXR::CAN& can_;
  LibXR::MicrosecondTimestamp last_online_time_{};
  Motor::Feedback feedback_{};
  LibXR::LatestSnapshot<LibXR::CAN::ClassicPack> feedback_frame_{
      LibXR::CAN::ClassicPack{}};
  const uint16_t tx_id_;
  bool has_feedback_ : 1 = false;
  bool overtemp_warned_ : 1 = false;
  LibXR::ErrorCode last_tx_status_ = LibXR::ErrorCode::OK;
};

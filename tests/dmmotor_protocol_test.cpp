#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

#include "DMMotor.hpp"
#include "linux_timebase.hpp"

namespace
{

int g_failures = 0;

void Check(bool cond, const char* expr, int line)
{
  if (!cond)
  {
    std::fprintf(stderr, "FAIL line %d: %s\n", line, expr);
    ++g_failures;
  }
}

#define CHECK(expr) Check((expr), #expr, __LINE__)

float ReadFloatLE(const uint8_t* data)
{
  const uint32_t raw = static_cast<uint32_t>(data[0]) |
                       (static_cast<uint32_t>(data[1]) << 8) |
                       (static_cast<uint32_t>(data[2]) << 16) |
                       (static_cast<uint32_t>(data[3]) << 24);
  return std::bit_cast<float>(raw);
}

uint16_t ReadUint16LE(const uint8_t* data)
{
  return static_cast<uint16_t>(static_cast<uint16_t>(data[0]) |
                               (static_cast<uint16_t>(data[1]) << 8));
}

bool Near(float a, float b, float eps = 1e-4f) { return std::abs(a - b) <= eps; }

class FakeCAN : public LibXR::CAN
{
 public:
  LibXR::ErrorCode SetConfig(const Configuration&) override
  {
    return LibXR::ErrorCode::OK;
  }

  uint32_t GetClockFreq() const override { return 1000000U; }

  LibXR::ErrorCode AddMessage(const ClassicPack& pack) override
  {
    if (next_tx_status == LibXR::ErrorCode::OK)
    {
      tx_frames.push_back(pack);
    }
    return next_tx_status;
  }

  void InjectRx(const ClassicPack& pack) { OnMessage(pack, false); }

  void Clear() { tx_frames.clear(); }

  std::vector<ClassicPack> tx_frames;
  LibXR::ErrorCode next_tx_status = LibXR::ErrorCode::OK;
};

LibXR::CAN::ClassicPack MakeFeedbackPack(uint32_t id, uint8_t state, uint8_t error_id,
                                         uint16_t pos_u, uint16_t vel_u, uint16_t tor_u,
                                         uint8_t temp_mos, uint8_t temp_rotor,
                                         uint8_t dlc = 8)
{
  LibXR::CAN::ClassicPack pack{};
  pack.id = id;
  pack.type = LibXR::CAN::Type::STANDARD;
  pack.dlc = dlc;
  pack.data[0] = static_cast<uint8_t>(((state & 0x0FU) << 4) | (error_id & 0x0FU));
  pack.data[1] = static_cast<uint8_t>(pos_u >> 8);
  pack.data[2] = static_cast<uint8_t>(pos_u);
  pack.data[3] = static_cast<uint8_t>(vel_u >> 4);
  pack.data[4] = static_cast<uint8_t>(((vel_u & 0x0FU) << 4) | (tor_u >> 8));
  pack.data[5] = static_cast<uint8_t>(tor_u);
  pack.data[6] = temp_mos;
  pack.data[7] = temp_rotor;
  return pack;
}

void CheckSpecialFrame(const LibXR::CAN::ClassicPack& pack, uint16_t expected_id,
                       uint8_t expected_cmd)
{
  CHECK(pack.id == expected_id);
  CHECK(pack.type == LibXR::CAN::Type::STANDARD);
  CHECK(pack.dlc == 8);
  for (int i = 0; i < 7; ++i)
  {
    CHECK(pack.data[i] == 0xFF);
  }
  CHECK(pack.data[7] == expected_cmd);
}

void TestProtocolIdsAndSpecialCommands()
{
  FakeCAN can;

  DMMotor mit(can, {.can_id = 1, .control_type = DMMotor::ControlType::MIT});
  DMMotor pv(can, {.can_id = 2, .control_type = DMMotor::ControlType::PV});
  DMMotor vel(can, {.can_id = 3, .control_type = DMMotor::ControlType::V});
  DMMotor pvt(can, {.can_id = 4,
                    .control_type = DMMotor::ControlType::PVT,
                    .pvt_max_torque = 20.0f});

  CHECK(mit.GetControlId() == 0x001);
  CHECK(mit.GetFeedbackId() == 0x011);
  CHECK(pv.GetControlId() == 0x102);
  CHECK(pv.GetFeedbackId() == 0x012);
  CHECK(vel.GetControlId() == 0x203);
  CHECK(vel.GetFeedbackId() == 0x013);
  CHECK(pvt.GetControlId() == 0x304);
  CHECK(pvt.GetFeedbackId() == 0x014);

  mit.MITControl(0.0f, 0.0f, 1.0f, 0.5f, 0.0f);
  CHECK(mit.GetLastTxStatus() == LibXR::ErrorCode::OK);
  CHECK(can.tx_frames.size() == 1);
  CHECK(can.tx_frames.back().id == 0x001);
  CHECK(can.tx_frames.back().dlc == 8);

  Motor::MotorCmd pv_cmd{};
  pv_cmd.mode = Motor::ControlMode::MODE_POSITION;
  pv_cmd.position = 1.0f;
  pv_cmd.velocity = 2.0f;
  pv.Control(pv_cmd);
  CHECK(pv.GetLastTxStatus() == LibXR::ErrorCode::OK);
  CHECK(can.tx_frames.back().id == 0x102);
  CHECK(can.tx_frames.back().dlc == 8);

  Motor::MotorCmd v_cmd{};
  v_cmd.mode = Motor::ControlMode::MODE_VELOCITY;
  v_cmd.velocity = 3.0f;
  vel.Control(v_cmd);
  CHECK(vel.GetLastTxStatus() == LibXR::ErrorCode::OK);
  CHECK(can.tx_frames.back().id == 0x203);
  CHECK(can.tx_frames.back().dlc == 4);

  Motor::MotorCmd pvt_cmd{};
  pvt_cmd.mode = Motor::ControlMode::MODE_POSITION;
  pvt_cmd.position = 1.0f;
  pvt_cmd.velocity = 2.0f;
  pvt_cmd.torque = 5.0f;
  pvt.Control(pvt_cmd);
  CHECK(pvt.GetLastTxStatus() == LibXR::ErrorCode::OK);
  CHECK(can.tx_frames.back().id == 0x304);
  CHECK(can.tx_frames.back().dlc == 8);

  can.Clear();
  const std::array<DMMotor*, 4> motors = {&mit, &pv, &vel, &pvt};
  const std::array<uint16_t, 4> expected_ids = {0x001, 0x102, 0x203, 0x304};
  for (size_t i = 0; i < motors.size(); ++i)
  {
    motors[i]->ClearError();
    CheckSpecialFrame(can.tx_frames.back(), expected_ids[i], 0xFB);
    motors[i]->Enable();
    CheckSpecialFrame(can.tx_frames.back(), expected_ids[i], 0xFC);
    motors[i]->Disable();
    CheckSpecialFrame(can.tx_frames.back(), expected_ids[i], 0xFD);
    motors[i]->Relax();
    CheckSpecialFrame(can.tx_frames.back(), expected_ids[i], 0xFD);
    motors[i]->SaveZeroPoint();
    CheckSpecialFrame(can.tx_frames.back(), expected_ids[i], 0xFE);
  }
}

void TestInvalidConfigurations()
{
  const float nan_val = std::numeric_limits<float>::quiet_NaN();
  const float inf_val = std::numeric_limits<float>::infinity();

  const std::array<DMMotor::Param, 8> bad_params = {
      DMMotor::Param{.can_id = 0},
      DMMotor::Param{.can_id = 0x100},
      DMMotor::Param{.can_id = 1, .feedback_id = 0x800},
      DMMotor::Param{.can_id = 1, .p_max = 0.0f},
      DMMotor::Param{.can_id = 1, .p_max = -1.0f},
      DMMotor::Param{.can_id = 1, .v_max = nan_val},
      DMMotor::Param{.can_id = 1, .t_max = inf_val},
      DMMotor::Param{.can_id = 1,
                     .control_type = DMMotor::ControlType::PVT,
                     .pvt_max_torque = 0.0f},
  };

  for (const auto& param : bad_params)
  {
    CHECK(!DMMotor::IsParamValid(param));
    FakeCAN can;
    DMMotor motor(can, param);
    CHECK(motor.GetControlId() == 0);
    CHECK(motor.GetFeedbackId() == 0);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);

    can.InjectRx(MakeFeedbackPack(0x11, 1, 0, 0x8000, 0x800, 0x800, 30, 30));
    CHECK(motor.Update() == LibXR::ErrorCode::OK);
    CHECK(!motor.IsOnline());

    motor.Enable();
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);
    motor.MITControl(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_POSITION;
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);
    CHECK(can.tx_frames.empty());
  }
}

void TestMitReservedFramesAndAdjacentValid()
{
  FakeCAN can;
  DMMotor motor(can, {.can_id = 1});

  // 在默认量程（12.5, 30, 10）下，满位置、满速度、满 kp、满 kd，
  // 调节力矩码使其依次编码为 0xFFB..0xFFE。
  for (uint16_t tor_code = 0xFFB; tor_code <= 0xFFE; ++tor_code)
  {
    const float tor = (2.0f * tor_code / 4095.0f - 1.0f) * 10.0f + 0.001f;
    can.Clear();
    motor.MITControl(12.5f, 30.0f, 500.0f, 5.0f, tor);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);
    CHECK(can.tx_frames.empty());
  }

  // 通过 Control(MODE_MIT) 路径同样拦截 0xFFE。
  Motor::MotorCmd cmd{};
  cmd.mode = Motor::ControlMode::MODE_MIT;
  cmd.position = 12.5f;
  cmd.velocity = 30.0f;
  cmd.kp = 500.0f;
  cmd.kd = 5.0f;
  cmd.torque = 9.999f;
  motor.Control(cmd);
  CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);
  CHECK(can.tx_frames.empty());

  // 相邻合法码 0xFFA 和 0xFFF 允许发送。
  const float tor_ffa = (2.0f * 0xFFA / 4095.0f - 1.0f) * 10.0f + 0.001f;
  motor.MITControl(12.5f, 30.0f, 500.0f, 5.0f, tor_ffa);
  CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
  CHECK(can.tx_frames.size() == 1);
  CHECK(can.tx_frames.back().data[7] == 0xFA);

  motor.MITControl(12.5f, 30.0f, 500.0f, 5.0f, 10.0f);
  CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
  CHECK(can.tx_frames.size() == 2);
  CHECK(can.tx_frames.back().data[7] == 0xFF);

  // 非全 0xFF 前缀、末字节为 0xFC 允许发送。
  const float tor_ffc = (2.0f * 0xFFC / 4095.0f - 1.0f) * 10.0f + 0.001f;
  motor.MITControl(0.0f, 30.0f, 500.0f, 5.0f, tor_ffc);
  CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
  CHECK(can.tx_frames.size() == 3);
  CHECK(can.tx_frames.back().data[7] == 0xFC);

  // 反向时以负满量程复现保留帧同样被拒发。
  DMMotor rev(can, {.can_id = 2, .reverse = true});
  can.Clear();
  rev.MITControl(-12.5f, -30.0f, 500.0f, 5.0f, -9.999f);
  CHECK(rev.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);
  CHECK(can.tx_frames.empty());
}

void TestMitAll4096TorqueCodesAndGains()
{
  constexpr float p_max = 12.5f;
  constexpr float v_max = 30.0f;
  constexpr float t_max = 10.0f;

  for (bool reverse : {false, true})
  {
    FakeCAN can;
    DMMotor motor(can, {.can_id = 1,
                        .reverse = reverse,
                        .p_max = p_max,
                        .v_max = v_max,
                        .t_max = t_max});

    // 验证 kp/kd 满量程在常规和 -ffast-math 下均精确编码为 4095。
    motor.MITControl(0.0f, 0.0f, 600.0f, 10.0f, 0.0f);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
    const auto& gain_pack = can.tx_frames.back();
    const uint16_t kp_u =
        static_cast<uint16_t>(((gain_pack.data[3] & 0x0FU) << 8) | gain_pack.data[4]);
    const uint16_t kd_u =
        static_cast<uint16_t>((gain_pack.data[5] << 4) | (gain_pack.data[6] >> 4));
    CHECK(kp_u == 4095);
    CHECK(kd_u == 4095);

    // 遍历全部 4096 个力矩码（目标位置设为 0，避开全 0xFF 保留帧前缀）。
    for (uint16_t code = 0; code <= 4095; ++code)
    {
      const float motor_tor = (2.0f * static_cast<float>(code) / 4095.0f - 1.0f) * t_max;
      // 朝远离零点方向施加微小余量，避免截断少 1 LSB；两端同时验证限幅。
      const float step = (2.0f * t_max) / 4095.0f;
      const float eps = step * 0.25f;
      const float padded_motor_tor = code == 4095 ? (t_max + 5.0f) : (motor_tor + eps);
      const float cmd_tor = reverse ? -padded_motor_tor : padded_motor_tor;

      can.Clear();
      motor.MITControl(0.0f, 0.0f, 0.0f, 0.0f, cmd_tor);
      CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
      CHECK(can.tx_frames.size() == 1);
      const auto& pack = can.tx_frames.back();
      const uint16_t encoded_tor =
          static_cast<uint16_t>(((pack.data[6] & 0x0FU) << 8) | pack.data[7]);
      CHECK(encoded_tor == code);
    }

    // 负超量程限幅至 0。
    can.Clear();
    motor.MITControl(0.0f, 0.0f, 0.0f, 0.0f, reverse ? 99.0f : -99.0f);
    const auto& low_pack = can.tx_frames.back();
    const uint16_t low_tor =
        static_cast<uint16_t>(((low_pack.data[6] & 0x0FU) << 8) | low_pack.data[7]);
    CHECK(low_tor == 0);
  }
}

void TestPvVelocityAndPvtFormats()
{
  // PV 模式：pos 随 reverse 取反，vel 始终按幅值编码。
  for (bool reverse : {false, true})
  {
    FakeCAN can;
    DMMotor motor(can, {.can_id = 5,
                        .reverse = reverse,
                        .control_type = DMMotor::ControlType::PV});
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_POSITION;
    cmd.position = 18.5f;  // 多圈位置不被 p_max 限幅

    cmd.velocity = 7.25f;
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
    CHECK(can.tx_frames.back().id == 0x105);
    CHECK(can.tx_frames.back().dlc == 8);
    CHECK(Near(ReadFloatLE(can.tx_frames.back().data), reverse ? -18.5f : 18.5f));
    CHECK(Near(ReadFloatLE(can.tx_frames.back().data + 4), 7.25f));

    cmd.velocity = -7.25f;
    motor.Control(cmd);
    CHECK(Near(ReadFloatLE(can.tx_frames.back().data), reverse ? -18.5f : 18.5f));
    CHECK(Near(ReadFloatLE(can.tx_frames.back().data + 4), 7.25f));
  }

  // V 模式：DLC = 4，速度随 reverse 取反。
  for (bool reverse : {false, true})
  {
    FakeCAN can;
    DMMotor motor(can, {.can_id = 6,
                        .reverse = reverse,
                        .control_type = DMMotor::ControlType::V});
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_VELOCITY;
    cmd.velocity = 42.0f;  // 超过 v_max=30 不被限幅
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
    CHECK(can.tx_frames.back().id == 0x206);
    CHECK(can.tx_frames.back().dlc == 4);
    CHECK(Near(ReadFloatLE(can.tx_frames.back().data), reverse ? -42.0f : 42.0f));
  }

  // PVT 模式：pos 随 reverse 取反，v_des/i_des 按幅值限幅编码。
  for (bool reverse : {false, true})
  {
    FakeCAN can;
    DMMotor motor(can, {.can_id = 7,
                        .reverse = reverse,
                        .control_type = DMMotor::ControlType::PVT,
                        .pvt_max_torque = 20.0f});
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_POSITION;
    cmd.position = -3.5f;
    cmd.velocity = -12.34f;
    cmd.torque = -5.0f;
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
    CHECK(can.tx_frames.back().id == 0x307);
    CHECK(can.tx_frames.back().dlc == 8);
    CHECK(Near(ReadFloatLE(can.tx_frames.back().data), reverse ? 3.5f : -3.5f));
    CHECK(ReadUint16LE(can.tx_frames.back().data + 4) == 1234);
    CHECK(ReadUint16LE(can.tx_frames.back().data + 6) == 2500);

    // 速度上限 100 rad/s -> 10000，电流上限 pvt_max_torque -> 10000。
    cmd.velocity = 150.0f;
    cmd.torque = 25.0f;
    motor.Control(cmd);
    CHECK(ReadUint16LE(can.tx_frames.back().data + 4) == 10000);
    CHECK(ReadUint16LE(can.tx_frames.back().data + 6) == 10000);
  }
}

void TestErrorPathsAndTorqueMode()
{
  FakeCAN can;
  DMMotor mit(can, {.can_id = 1, .control_type = DMMotor::ControlType::MIT});
  DMMotor pv(can, {.can_id = 2, .control_type = DMMotor::ControlType::PV});

  // 协议不匹配 -> STATE_ERR。
  Motor::MotorCmd cmd{};
  cmd.mode = Motor::ControlMode::MODE_POSITION;
  mit.Control(cmd);
  CHECK(mit.GetLastTxStatus() == LibXR::ErrorCode::STATE_ERR);

  cmd.mode = Motor::ControlMode::MODE_VELOCITY;
  pv.Control(cmd);
  CHECK(pv.GetLastTxStatus() == LibXR::ErrorCode::STATE_ERR);

  // MODE_CURRENT -> NOT_SUPPORT。
  cmd.mode = Motor::ControlMode::MODE_CURRENT;
  mit.Control(cmd);
  CHECK(mit.GetLastTxStatus() == LibXR::ErrorCode::NOT_SUPPORT);

  // NaN / Inf -> ARG_ERR。
  mit.MITControl(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, 0.0f, 0.0f);
  CHECK(mit.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);
  mit.MITControl(0.0f, std::numeric_limits<float>::infinity(), 0.0f, 0.0f, 0.0f);
  CHECK(mit.GetLastTxStatus() == LibXR::ErrorCode::ARG_ERR);
  CHECK(can.tx_frames.empty());

  // MODE_TORQUE：仅设力矩，其余字段编码为 0（中点）。
  cmd.mode = Motor::ControlMode::MODE_TORQUE;
  cmd.position = 9.0f;
  cmd.velocity = 9.0f;
  cmd.kp = 100.0f;
  cmd.kd = 2.0f;
  cmd.torque = 0.0f;
  mit.Control(cmd);
  CHECK(mit.GetLastTxStatus() == LibXR::ErrorCode::OK);
  const auto& pack = can.tx_frames.back();
  const uint16_t pos_u = static_cast<uint16_t>((pack.data[0] << 8) | pack.data[1]);
  const uint16_t vel_u = static_cast<uint16_t>((pack.data[2] << 4) | (pack.data[3] >> 4));
  const uint16_t kp_u =
      static_cast<uint16_t>(((pack.data[3] & 0x0FU) << 8) | pack.data[4]);
  const uint16_t kd_u = static_cast<uint16_t>((pack.data[5] << 4) | (pack.data[6] >> 4));
  CHECK(pos_u == 0x7FFF);
  CHECK(vel_u == 0x7FF);
  CHECK(kp_u == 0);
  CHECK(kd_u == 0);
}

void TestFeedbackDecodingAndOnlineState()
{
  FakeCAN can;
  DMMotor motor(can, {.can_id = 3,
                      .feedback_id = 0x123,
                      .p_max = 12.5f,
                      .v_max = 30.0f,
                      .t_max = 10.0f});
  CHECK(motor.GetFeedbackId() == 0x123);
  CHECK(!motor.IsOnline());
  CHECK(motor.Update() == LibXR::ErrorCode::OK);
  CHECK(!motor.IsOnline());

  // 无符号 16 位边界：0x0000 -> -p_max, 0x8000 -> 接近 0+, 0xFFFF -> +p_max。
  can.InjectRx(MakeFeedbackPack(0x123, 0x1, 0xA, 0x0000, 0x000, 0xFFF, 40, 55));
  CHECK(motor.Update() == LibXR::ErrorCode::OK);
  CHECK(motor.IsOnline());
  const auto first_ts = motor.GetLastOnlineTime();
  CHECK(motor.GetFeedback().state == 0x1);
  CHECK(motor.GetFeedback().error_id == 0xA);
  CHECK(Near(motor.GetAngle(), -12.5f));
  CHECK(Near(motor.GetOmega(), -30.0f));
  CHECK(Near(motor.GetTor(), 10.0f));
  CHECK(Near(motor.GetTorque(), motor.GetTor()));
  CHECK(Near(motor.GetFeedback().temp, 55.0f));

  // 0x8000 必须解为正值（回归：旧 int16_t 符号扩展会解成负值）。
  can.InjectRx(MakeFeedbackPack(0x123, 0x2, 0x0, 0x8000, 0x800, 0x800, 62, 58));
  CHECK(motor.Update() == LibXR::ErrorCode::OK);
  CHECK(motor.GetAngle() > 0.0f);
  CHECK(Near(motor.GetAngle(), 12.5f / 65535.0f, 1e-4f));
  CHECK(Near(motor.GetFeedback().temp, 62.0f));

  can.InjectRx(MakeFeedbackPack(0x123, 0x2, 0x0, 0xFFFF, 0xFFF, 0x000, 30, 30));
  CHECK(motor.Update() == LibXR::ErrorCode::OK);
  CHECK(Near(motor.GetAngle(), 12.5f));
  CHECK(Near(motor.GetOmega(), 30.0f));
  CHECK(Near(motor.GetTor(), -10.0f));

  // DLC != 8 返回 SIZE_ERR 并保留上次有效反馈和时间戳。
  const auto saved_ts = motor.GetLastOnlineTime();
  CHECK(saved_ts >= first_ts);
  can.InjectRx(MakeFeedbackPack(0x123, 0x5, 0x9, 0x0000, 0x000, 0x000, 99, 99, 7));
  CHECK(motor.Update() == LibXR::ErrorCode::SIZE_ERR);
  CHECK(Near(motor.GetAngle(), 12.5f));
  CHECK(Near(motor.GetFeedback().temp, 30.0f));
  CHECK(motor.GetLastOnlineTime() == saved_ts);

  // reverse = true 取反所有有符号反馈字段。
  FakeCAN rev_can;
  DMMotor rev(rev_can, {.can_id = 3, .reverse = true, .p_max = 12.5f});
  rev_can.InjectRx(MakeFeedbackPack(0x13, 0x1, 0x0, 0xFFFF, 0xFFF, 0xFFF, 25, 26));
  CHECK(rev.Update() == LibXR::ErrorCode::OK);
  CHECK(Near(rev.GetAngle(), -12.5f));
  CHECK(Near(rev.GetOmega(), -30.0f));
  CHECK(Near(rev.GetTor(), -10.0f));
}

void TestOvertemperatureProtection()
{
  // V 模式阈值：85 °C 正常，86 °C 仅发 0xFD 失能帧（STATE_ERR）。
  {
    FakeCAN can;
    DMMotor motor(can, {.can_id = 1, .control_type = DMMotor::ControlType::V});
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_VELOCITY;
    cmd.velocity = 5.0f;

    can.InjectRx(MakeFeedbackPack(0x11, 1, 0, 0x8000, 0x800, 0x800, 85, 80));
    CHECK(motor.Update() == LibXR::ErrorCode::OK);
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
    CHECK(can.tx_frames.size() == 1);
    CHECK(can.tx_frames.back().dlc == 4);

    can.Clear();
    can.InjectRx(MakeFeedbackPack(0x11, 1, 0, 0x8000, 0x800, 0x800, 86, 80));
    CHECK(motor.Update() == LibXR::ErrorCode::OK);
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::STATE_ERR);
    CHECK(can.tx_frames.size() == 1);
    CheckSpecialFrame(can.tx_frames.back(), 0x201, 0xFD);

    // 连续过温仍发失能帧；CAN 返回 FULL 时保留 FULL。
    can.Clear();
    can.next_tx_status = LibXR::ErrorCode::FULL;
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::FULL);
    CHECK(can.tx_frames.empty());

    // 温度降回阈值以下后恢复正常控制，再次过温仍拦截。
    can.next_tx_status = LibXR::ErrorCode::OK;
    can.InjectRx(MakeFeedbackPack(0x11, 1, 0, 0x8000, 0x800, 0x800, 80, 80));
    CHECK(motor.Update() == LibXR::ErrorCode::OK);
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::OK);
    CHECK(can.tx_frames.size() == 1);
    CHECK(can.tx_frames.back().dlc == 4);

    can.Clear();
    can.InjectRx(MakeFeedbackPack(0x11, 1, 0, 0x8000, 0x800, 0x800, 87, 80));
    CHECK(motor.Update() == LibXR::ErrorCode::OK);
    motor.Control(cmd);
    CHECK(motor.GetLastTxStatus() == LibXR::ErrorCode::STATE_ERR);
    CHECK(can.tx_frames.size() == 1);
    CheckSpecialFrame(can.tx_frames.back(), 0x201, 0xFD);
  }

  // MIT/PV/PVT 阈值：90 °C 正常，91 °C 仅发 0xFD 失能帧（STATE_ERR）。
  {
    FakeCAN can;
    DMMotor mit(can, {.can_id = 1, .control_type = DMMotor::ControlType::MIT});
    can.InjectRx(MakeFeedbackPack(0x11, 1, 0, 0x8000, 0x800, 0x800, 90, 90));
    CHECK(mit.Update() == LibXR::ErrorCode::OK);
    mit.MITControl(0.0f, 0.0f, 1.0f, 0.5f, 0.0f);
    CHECK(mit.GetLastTxStatus() == LibXR::ErrorCode::OK);
    CHECK(can.tx_frames.size() == 1);

    can.Clear();
    can.InjectRx(MakeFeedbackPack(0x11, 1, 0, 0x8000, 0x800, 0x800, 91, 90));
    CHECK(mit.Update() == LibXR::ErrorCode::OK);
    mit.MITControl(0.0f, 0.0f, 1.0f, 0.5f, 0.0f);
    CHECK(mit.GetLastTxStatus() == LibXR::ErrorCode::STATE_ERR);
    CHECK(can.tx_frames.size() == 1);
    CheckSpecialFrame(can.tx_frames.back(), 0x001, 0xFD);
  }
}

}  // namespace

int main()
{
  LibXR::LinuxTimebase timebase;
  (void)timebase;

  TestProtocolIdsAndSpecialCommands();
  TestInvalidConfigurations();
  TestMitReservedFramesAndAdjacentValid();
  TestMitAll4096TorqueCodesAndGains();
  TestPvVelocityAndPvtFormats();
  TestErrorPathsAndTorqueMode();
  TestFeedbackDecodingAndOnlineState();
  TestOvertemperatureProtection();

  if (g_failures != 0)
  {
    std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
    return EXIT_FAILURE;
  }
  std::printf("All DMMotor protocol tests passed.\n");
  return EXIT_SUCCESS;
}

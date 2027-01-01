#pragma once
// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: RG SP4310-10 电机驱动（自定义 CAN V3.09，须核对实机协议） / RG motor driver for verified custom CAN V3.09 devices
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
#include "timebase.hpp"

/**
 * @brief 自定义 CAN V3.09b0。由一个控制任务串行调用 Update / Enable / Control。
 *        CAN callbacks publish snapshots. One task owns the motor and its state.
 */
class RGMotor : public Motor
{
 public:
  enum class Model : uint8_t
  {
    MOTOR_NONE = 0,
    MOTOR_SP4310_10,
  };

  struct Param
  {
    Model model;
    bool reverse;             ///< 命令和反馈方向同时取反
    uint16_t can_id;          ///< 单机地址 1..254
    bool protocol_confirmed;  ///< 实机固件与本协议匹配后才允许通信
    float current_limit_a;    ///< MODE_CURRENT 满量程对应的 Q 轴电流 (A)
    uint16_t timeout_ms;      ///< 本机反馈超时及驱动板通信看门狗 (ms)
  };

  RGMotor(LibXR::CAN& can_bus,
          const Param& param = {.model = RGMotor::Model::MOTOR_SP4310_10,
                                .reverse = false,
                                .can_id = 1,
                                .protocol_confirmed = false,
                                .current_limit_a = 0.0f,
                                .timeout_ms = 50})
      : param_(param), can_(can_bus)
  {
    if (Configured())
    {
      auto callback = LibXR::CAN::Callback::Create(RxCallback, this);
      can_.Register(callback, LibXR::CAN::Type::STANDARD,
                    LibXR::CAN::FilterMode::ID_RANGE, param_.can_id, param_.can_id);
    }
  }

  /// 此协议收到控制帧就执行。Enable 只在本地开放控制，首帧由 Control 下发。
  void Enable() override
  {
    if (feedback_.state == 0 && Online() && feedback_.error_id == 0)
    {
      last_control_ms_ = LibXR::Timebase::GetMilliseconds();
      feedback_.state = 1;
    }
  }

  /// 关闭输出后等待 0xCF 应答。即使发送队列一时满了，Update 仍会重试。
  void Disable() override
  {
    if (feedback_.state == 1)
    {
      StopOutput();
    }
  }

  void Relax() override { Disable(); }

  /**
   * @brief 上电时读取力矩常数和 MIT 量程，验证通信超时设置。
   *        C0/C1/C2 应答只包含部分数据，普通控制另取 A4 作为完整运动反馈。
   */
  LibXR::ErrorCode Update() override
  {
    if (!Configured())
    {
      return LibXR::ErrorCode::ARG_ERR;
    }

    // 先检查上一周期的时间戳。新到的报文不能掩盖任务长时间停顿或电机重启。
    if (step_ == RUN &&
        (!Fresh(last_motion_ms_) || !Fresh(last_status_ms_) ||
         (feedback_.state == 1 && !Fresh(last_control_ms_))))
    {
      StopOutput();
      return LibXR::ErrorCode::NO_RESPONSE;
    }

    Sample sample{};
    if (config_frame_.LoadLatest(sample) && step_ != RUN && requested_ &&
        sample.frame.data[0] == step_ && Fresh(sample.time_ms))
    {
      AcceptStep(sample.frame.data);
    }
    if (step_ != RUN)
    {
      if (step_ == SAVE_ZERO)
      {
        // 写零会持久化，等待确认，超时后只请求停机。
        const uint32_t now = LibXR::Timebase::GetMilliseconds();
        if (now - request_ms_ >= 100)
        {
          StopOutput();
        }
        return LibXR::ErrorCode::NO_RESPONSE;
      }
      return SendStep(LibXR::Timebase::GetMilliseconds());
    }

    if (status_frame_.LoadLatest(sample) && Fresh(sample.time_ms))
    {
      const auto& data = sample.frame.data;
      feedback_.error_id = data[0] == CLEAR ? data[1] : data[7];
      if (data[0] == STATUS)
      {
        if (feedback_.state == 0 && data[6] != 0)
        {
          StopOutput();
          return LibXR::ErrorCode::STATE_ERR;
        }
        feedback_.temp = data[5];
        last_status_ms_ = sample.time_ms;
        have_status_ = true;
      }
    }
    if (motion_frame_.LoadLatest(sample) && Fresh(sample.time_ms) &&
        (sample.frame.data[0] == MIT_FEEDBACK) == mit_active_)
    {
      Decode(sample.frame.data);
      last_motion_ms_ = sample.time_ms;
      have_motion_ = true;
    }

    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    if (feedback_.error_id != 0 && feedback_.state == 1)
    {
      Disable();
      return LibXR::ErrorCode::FAILED;
    }
    // 普通电流环需要连续的角度和速度。MIT 每次控制自带 F1 反馈。
    if (!mit_active_ && (!motion_requested_ || now - motion_request_ms_ >= 2))
    {
      const auto result = Send(Command(MOTION));
      if (result != LibXR::ErrorCode::OK)
      {
        Disable();
        return result;
      }
      motion_requested_ = true;
      motion_request_ms_ = now;
    }
    if (!status_requested_ || now - status_request_ms_ >= param_.timeout_ms / 2U)
    {
      const auto result = Send(Command(STATUS));
      if (result != LibXR::ErrorCode::OK)
      {
        Disable();
        return result;
      }
      status_requested_ = true;
      status_request_ms_ = now;
    }
    if (feedback_.error_id != 0)
    {
      return LibXR::ErrorCode::FAILED;
    }
    return Online() ? LibXR::ErrorCode::OK : LibXR::ErrorCode::NO_RESPONSE;
  }

  const Feedback& GetFeedback() override { return feedback_; }

  float GetAngle() const { return feedback_.position; }
  float GetTor() const { return feedback_.torque; }
  float GetOmega() const { return feedback_.omega; }

  void MITControl(float pos, float vel, float kp, float kd, float tor)
  {
    Control({.mode = MODE_MIT, .torque = tor, .position = pos, .velocity = vel,
             .kp = kp, .kd = kd});
  }

  bool Online() const
  {
    return step_ == RUN && have_motion_ && have_status_ && Fresh(last_motion_ms_) &&
           Fresh(last_status_ms_);
  }

  /**
   * @brief 电流模式沿用发射模块的 velocity 归一化输入。位置用 rad，
   *        速度用 rad/s，力矩用 N·m。C2 的限速由驱动板设置。
   */
  void Control(const MotorCmd& cmd) override
  {
    if (feedback_.state != 1)
    {
      return;
    }
    if (!Online() || feedback_.error_id != 0 || !Fresh(last_control_ms_) ||
        (mit_active_ && cmd.mode != MODE_MIT && cmd.mode != MODE_TORQUE))
    {
      Disable();
      return;
    }

    LibXR::ErrorCode result = LibXR::ErrorCode::ARG_ERR;
    switch (cmd.mode)
    {
      case MODE_CURRENT:
        if (std::isfinite(cmd.velocity))
        {
          const float normalized = std::clamp(cmd.velocity, -1.0f, 1.0f);
          result = SendTarget(CURRENT, normalized * param_.current_limit_a * 1000.0f);
        }
        break;
      case MODE_POSITION:
        result = SendTarget(POSITION, cmd.position * (16384.0f / TWO_PI_F));
        break;
      case MODE_VELOCITY:
        result = SendTarget(VELOCITY, cmd.velocity * (6000.0f / TWO_PI_F));
        break;
      case MODE_TORQUE:
        result = SendMIT(0.0f, 0.0f, 0.0f, 0.0f, cmd.torque);
        break;
      case MODE_MIT:
        result = SendMIT(cmd.position, cmd.velocity, cmd.kp, cmd.kd, cmd.torque);
        break;
      default:
        break;
    }
    if (result != LibXR::ErrorCode::OK)
    {
      Disable();
      return;
    }
    mit_active_ = cmd.mode == MODE_MIT || cmd.mode == MODE_TORQUE;
    last_control_ms_ = LibXR::Timebase::GetMilliseconds();
  }

  /// 故障恢复和永久写零只接受停机时的显式请求。
  void ClearError() override
  {
    if (step_ == RUN && feedback_.state == 0 && feedback_.error_id != 0)
    {
      Send(Command(CLEAR));
    }
  }

  void SaveZeroPoint() override
  {
    if (Online() && feedback_.state == 0 && feedback_.error_id == 0 &&
        Send(Command(SAVE_ZERO)) == LibXR::ErrorCode::OK)
    {
      StartStep(SAVE_ZERO);
      request_ms_ = LibXR::Timebase::GetMilliseconds();
      requested_ = true;
    }
  }

 private:
  using Frame = LibXR::CAN::ClassicPack;
  struct Sample
  {
    Frame frame;
    uint32_t time_ms;
  };

  enum CommandCode : uint8_t
  {
    RUN = 0,
    MOTION = 0xA4,
    STATUS = 0xAE,
    CLEAR = 0xAF,
    READ_KT = 0xB0,
    SAVE_ZERO = 0xB1,
    CURRENT = 0xC0,
    VELOCITY = 0xC1,
    POSITION = 0xC2,
    WATCHDOG = 0xCD,
    STOP = 0xCF,
    READ_RANGES = 0xF0,
    MIT_FEEDBACK = 0xF1,
  };

  static constexpr float TWO_PI_F = static_cast<float>(LibXR::TWO_PI);
  const Param param_;
  LibXR::CAN& can_;
  Feedback feedback_{};
  LibXR::LatestSnapshot<Sample> motion_frame_{Sample{}};
  LibXR::LatestSnapshot<Sample> status_frame_{Sample{}};
  LibXR::LatestSnapshot<Sample> config_frame_{Sample{}};

  CommandCode step_ = STOP;
  bool requested_ = false;
  uint32_t request_ms_ = 0;
  float torque_constant_ = 0.0f;
  float p_max_ = 0.0f;
  float v_max_ = 0.0f;
  float t_max_ = 0.0f;
  bool mit_active_ = false;
  uint32_t last_control_ms_ = 0;
  bool have_motion_ = false;
  bool have_status_ = false;
  bool motion_requested_ = false;
  bool status_requested_ = false;
  uint32_t last_motion_ms_ = 0;
  uint32_t last_status_ms_ = 0;
  uint32_t motion_request_ms_ = 0;
  uint32_t status_request_ms_ = 0;

  bool Configured() const
  {
    // A4 的 Q 轴反馈是有符号 16 位毫安。实际电机限值由配置给出。
    return param_.model == Model::MOTOR_SP4310_10 && param_.protocol_confirmed &&
           param_.can_id > 0 && param_.can_id < 255 && param_.timeout_ms >= 10 &&
           param_.current_limit_a >= 0.001f && param_.current_limit_a <= 32.767f;
  }

  bool Fresh(uint32_t stamp) const
  {
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    return now - stamp < param_.timeout_ms;
  }

  float Direction(float value) const { return param_.reverse ? -value : value; }

  static uint16_t Read16(const uint8_t* bytes)
  {
    return static_cast<uint16_t>(bytes[0] | (uint16_t{bytes[1]} << 8));
  }

  /// 中断只做分流和快照。参数、故障和运动反馈不能共用一个最新帧槽位。
  static void RxCallback(bool, RGMotor* self, const Frame& frame)
  {
    if (frame.type != LibXR::CAN::Type::STANDARD || frame.id != self->param_.can_id ||
        frame.dlc == 0 || frame.dlc > 8)
    {
      return;
    }
    const Sample sample{frame, LibXR::Timebase::GetMilliseconds()};
    const uint8_t code = frame.data[0];
    if ((code == MOTION && frame.dlc == 8 && Read16(frame.data + 6) < 16384) ||
        (code == MIT_FEEDBACK && frame.dlc == 7))
    {
      self->motion_frame_.Store(sample);
    }
    else if ((code == STATUS && frame.dlc == 8) || (code == CLEAR && frame.dlc == 2))
    {
      self->status_frame_.Store(sample);
    }
    else if ((code == READ_KT && frame.dlc == 7) ||
             (code == READ_RANGES && frame.dlc == 7) ||
             (code == WATCHDOG && frame.dlc == 5) || (code == STOP && frame.dlc == 8) ||
             (code == SAVE_ZERO && frame.dlc == 3))
    {
      self->config_frame_.Store(sample);
    }
  }

  Frame Command(CommandCode code) const
  {
    Frame frame{};
    frame.id = 0x100U | param_.can_id;
    frame.type = LibXR::CAN::Type::STANDARD;
    frame.dlc = 1;
    frame.data[0] = code;
    return frame;
  }

  LibXR::ErrorCode Send(const Frame& frame) { return can_.AddMessage(frame); }

  void StopOutput()
  {
    feedback_.state = 0;
    mit_active_ = false;
    StartStep(STOP);
    SendStep(LibXR::Timebase::GetMilliseconds());
  }

  void StartStep(CommandCode next)
  {
    step_ = next;
    requested_ = false;
    have_motion_ = have_status_ = false;
    motion_requested_ = status_requested_ = false;
  }

  LibXR::ErrorCode SendStep(uint32_t now)
  {
    if (requested_ && now - request_ms_ < 10)
    {
      return LibXR::ErrorCode::NO_RESPONSE;
    }
    auto frame = Command(step_);
    if (step_ == WATCHDOG)
    {
      // 0xCD 配置断电丢失。超时失能，附加动作位保持为 0。
      frame.dlc = 5;
      frame.data[1] = 1;
      frame.data[2] = static_cast<uint8_t>(param_.timeout_ms);
      frame.data[3] = static_cast<uint8_t>(param_.timeout_ms >> 8);
    }
    const auto result = Send(frame);
    if (result != LibXR::ErrorCode::OK)
    {
      return result;
    }
    requested_ = true;
    request_ms_ = now;
    return LibXR::ErrorCode::NO_RESPONSE;
  }

  void AcceptStep(const uint8_t* data)
  {
    switch (step_)
    {
      case SAVE_ZERO:
        StartStep(STOP);
        break;
      case STOP:
        if (data[6] == 0)
        {
          feedback_.error_id = data[7];
          StartStep(READ_KT);
        }
        break;
      case READ_KT:
      {
        const uint32_t bits = uint32_t{Read16(data + 2)} | (uint32_t{Read16(data + 4)} << 16);
        const float kt = std::bit_cast<float>(bits);
        // V3.09 的两个保留字节均为 0，旧版这里曾返回极对数和减速比。
        if (data[1] == 0 && data[6] == 0 && std::isfinite(kt) && kt > 0.0f)
        {
          torque_constant_ = kt;
          StartStep(READ_RANGES);
        }
        break;
      }
      case READ_RANGES:
        p_max_ = Read16(data + 1) * 0.1f;
        v_max_ = Read16(data + 3) * 0.01f;
        t_max_ = Read16(data + 5) * 0.01f;
        if (p_max_ > 0 && v_max_ > 0 && t_max_ > 0)
        {
          StartStep(WATCHDOG);
        }
        break;
      case WATCHDOG:
        if (data[1] == 1 && Read16(data + 2) == param_.timeout_ms && data[4] == 0)
        {
          // 只使用本次初始化之后收到的反馈。
          Sample discarded{};
          motion_frame_.LoadLatest(discarded);
          status_frame_.LoadLatest(discarded);
          StartStep(RUN);
          last_motion_ms_ = last_status_ms_ = LibXR::Timebase::GetMilliseconds();
        }
        break;
      default:
        break;
    }
  }

  static float FromMIT(uint16_t raw, float limit, uint16_t full_scale)
  {
    return (2.0f * raw / full_scale - 1.0f) * limit;
  }

  void Decode(const uint8_t* data)
  {
    if (data[0] == MIT_FEEDBACK)
    {
      const uint16_t pos = (uint16_t{data[1]} << 8) | data[2];
      const uint16_t vel = (uint16_t{data[3]} << 4) | (data[4] >> 4);
      const uint16_t tor = ((data[4] & 0x0F) << 8) | data[5];
      feedback_.position = Direction(FromMIT(pos, p_max_, 65535));
      feedback_.omega = Direction(FromMIT(vel, v_max_, 4095));
      feedback_.velocity = feedback_.omega * (60.0f / TWO_PI_F);
      feedback_.torque = Direction(FromMIT(tor, t_max_, 4095));
      if ((data[6] & 0x03) != 1)
      {
        feedback_.error_id = 1;  // 运控已退出或驱动故障，详细故障码见 AE。
      }
    }
    else
    {
      const auto milliamps = static_cast<int16_t>(Read16(data + 2));
      const auto centi_rpm = static_cast<int16_t>(Read16(data + 4));
      feedback_.temp = data[1];
      feedback_.torque = Direction(milliamps * 0.001f * torque_constant_);
      feedback_.velocity = Direction(centi_rpm * 0.01f);
      feedback_.omega = feedback_.velocity * (TWO_PI_F / 60.0f);
      feedback_.position = Direction(Read16(data + 6) * (TWO_PI_F / 16384.0f));
    }
    feedback_.abs_angle = LibXR::CycleValue<float>(feedback_.position);
  }

  LibXR::ErrorCode SendTarget(CommandCode code, float raw)
  {
    raw = Direction(raw);
    if (!std::isfinite(raw) || raw < -2147483648.0f || raw >= 2147483648.0f)
    {
      return LibXR::ErrorCode::ARG_ERR;
    }
    auto frame = Command(code);
    frame.dlc = 5;
    const auto value = static_cast<uint32_t>(static_cast<int32_t>(std::round(raw)));
    for (unsigned i = 0; i < 4; ++i)
    {
      frame.data[1 + i] = static_cast<uint8_t>(value >> (8 * i));
    }
    return Send(frame);
  }

  static uint16_t ToMIT(float value, float low, float high, uint16_t full_scale)
  {
    const float ratio = (std::clamp(value, low, high) - low) / (high - low);
    return static_cast<uint16_t>(std::round(ratio * full_scale));
  }

  LibXR::ErrorCode SendMIT(float position, float velocity, float kp, float kd, float torque)
  {
    if (!std::isfinite(position) || !std::isfinite(velocity) || !std::isfinite(kp) ||
        !std::isfinite(kd) || !std::isfinite(torque))
    {
      return LibXR::ErrorCode::ARG_ERR;
    }
    const auto pos = ToMIT(Direction(position), -p_max_, p_max_, 65535);
    const auto vel = ToMIT(Direction(velocity), -v_max_, v_max_, 4095);
    const auto p = ToMIT(kp, 0.0f, 500.0f, 4095);
    const auto d = ToMIT(kd, 0.0f, 5.0f, 4095);
    const auto tor = ToMIT(Direction(torque), -t_max_, t_max_, 4095);

    // 0x100 区分收发，另置 Bit[10] 标记 MIT。此帧没有首字节命令码。
    Frame frame{};
    frame.id = 0x500U | param_.can_id;
    frame.type = LibXR::CAN::Type::STANDARD;
    frame.dlc = 8;
    frame.data[0] = static_cast<uint8_t>(pos >> 8);
    frame.data[1] = static_cast<uint8_t>(pos);
    frame.data[2] = static_cast<uint8_t>(vel >> 4);
    frame.data[3] = static_cast<uint8_t>((vel << 4) | (p >> 8));
    frame.data[4] = static_cast<uint8_t>(p);
    frame.data[5] = static_cast<uint8_t>(d >> 4);
    frame.data[6] = static_cast<uint8_t>((d << 4) | (tor >> 8));
    frame.data[7] = static_cast<uint8_t>(tor);
    return Send(frame);
  }
};

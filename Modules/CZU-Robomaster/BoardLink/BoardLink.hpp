#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 单帧传输底盘运动量、模式及 Yaw 相对角 / Single-frame chassis motion, mode and relative yaw
depends: []
=== END MANIFEST === */
// clang-format on

#include <atomic>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numbers>

#include "can.hpp"
#include "latest_snapshot.hpp"
#include "message.hpp"
#include "thread.hpp"
#include "timebase.hpp"

/**
 * @brief 云台板发送完整底盘目标，底盘板在本地发布统一控制话题。
 *        Send a complete chassis target and publish it on the receiving board.
 */
class BoardLink
{
 public:
  enum class Role : uint8_t
  {
    GIMBAL = 1,  ///< 云台板
                 ///< Gimbal board
    CHASSIS = 2  ///< 底盘板
                 ///< Chassis board
  };

  /**
   * @brief 线上模式占两位，枚举值独立于底盘驱动。
   *        Two-bit wire codes independent of the chassis driver.
   */
  enum class Mode : uint8_t
  {
    RELAX = 0,        ///< 无力
                      ///< Motors disabled
    INDEPENDENT = 1,  ///< 独立移动
                      ///< Independent motion
    FOLLOW = 2,       ///< 跟随云台
                      ///< Follow the gimbal
    ROTOR = 3         ///< 小陀螺
                      ///< Continuous spin
  };

  /**
   * @brief 云台板控制模块发布的运动目标。
   *        Motion target supplied by the gimbal board's controller.
   */
  struct Control
  {
    float vx{}, vy{}, wz{};
    Mode mode = Mode::RELAX;
  };

  /**
   * @brief 底盘板每周期发布的完整目标，Yaw 为相对机械中位的角差。
   *        Complete chassis target with yaw relative to mechanical center.
   */
  struct ChassisData
  {
    float vx{}, vy{}, wz{};
    Mode mode = Mode::RELAX;
    float yaw{};  ///< 弧度，范围 [-π, π)
                  ///< Radians in [-pi, pi)
  };

  struct Param
  {
    Role role;
    uint32_t task_stack_depth = 2048;                  ///< 线程栈大小，单位为字节
                                                       ///< Thread stack size in bytes
    const char* control_topic = "board_link_control";  ///< 云台板控制输入
                                                       ///< Control input on the gimbal board
    const char* yaw_topic = "yawmotor_angle";          ///< 云台板相对角输入
                                                       ///< Relative yaw input on the gimbal board
    const char* chassis_topic = "chassis_control";     ///< 底盘板统一输出
                                                       ///< Combined output on the chassis board
  };

  static constexpr uint16_t CONTROL_ID = 0x101;
  static constexpr uint16_t ACK_ID = 0x102;
  static constexpr uint32_t PERIOD_MS = 2;
  static constexpr uint32_t TIMEOUT_MS = 20;

  BoardLink(LibXR::CAN& can_bus, const Param& param)
      : can_(can_bus), role_(param.role), pending_stack_depth_(param.task_stack_depth)
  {
    REQUIRE(pending_stack_depth_ > 0);
    if (role_ == Role::GIMBAL)
    {
      REQUIRE(param.control_topic && param.control_topic[0]);
      REQUIRE(param.yaw_topic && param.yaw_topic[0]);
      auto control = LibXR::Topic::Callback::Create(OnTopic<Control>, &control_input_);
      auto yaw = LibXR::Topic::Callback::Create(OnTopic<float>, &yaw_input_);
      LibXR::Topic::CreateTopic<Control>(param.control_topic).RegisterCallback(control);
      LibXR::Topic::CreateTopic<float>(param.yaw_topic).RegisterCallback(yaw);
      tx_ = {CONTROL_ID, LibXR::CAN::Type::STANDARD, sizeof(Payload), {}};
    }
    else
    {
      REQUIRE(role_ == Role::CHASSIS && param.chassis_topic && param.chassis_topic[0]);
      chassis_topic_ = LibXR::Topic::CreateTopic<ChassisData>(param.chassis_topic);
      tx_ = {ACK_ID, LibXR::CAN::Type::STANDARD, 0, {}};
    }

    auto rx = LibXR::CAN::Callback::Create(RxCallback, this);
    const auto id = role_ == Role::GIMBAL ? ACK_ID : CONTROL_ID;
    can_.Register(rx, LibXR::CAN::Type::STANDARD, LibXR::CAN::FilterMode::ID_RANGE, id, id);
  }

  /**
   * @brief 只反映本板 CAN 接收状态，在线时仍可能处于 RELAX。
   *        Local CAN reception only. An online link can still command RELAX.
   */
  bool Online() const
  {
    const uint32_t last = last_rx_;
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    return online_ && now - last < TIMEOUT_MS;
  }

  void OnMonitor()
  {
    if (pending_stack_depth_)
    {
      thread_.Create(this, ThreadFunction, "BoardLink", pending_stack_depth_,
                     LibXR::Thread::Priority::MEDIUM);
      pending_stack_depth_ = 0;
    }
    can_.GetErrorState(can_error_);
  }

 private:
  using Frame = LibXR::CAN::ClassicPack;
  static constexpr float SCALE = 10000.0f;
  static constexpr int YAW_BITS = 14;
  static constexpr int YAW_STEPS = 1 << YAW_BITS;
  static constexpr float TURN = 2.0f * std::numbers::pi_v<float>;

  // B0～5 为三个有符号运动量，B6～7 低 14 位为角度，高 2 位为模式。
  // Three signed components followed by 14 yaw bits and two high mode bits.
  struct Payload
  {
    int16_t vx, vy, wz;
    uint16_t yaw_mode;
  };
  static_assert(sizeof(Payload) == 8 && std::endian::native == std::endian::little);

  template <typename T>
  struct Sample
  {
    T value{};
    uint32_t time{};
  };

  template <typename T>
  using Snapshot = LibXR::LatestSnapshot<Sample<T>>;

  struct Counters
  {
    std::atomic<uint32_t> invalid{0};
    uint32_t queued{}, full{}, failed{};
  };

  template <typename T>
  static void OnTopic(bool, Snapshot<T>* target, const T& value)
  {
    target->Store({value, LibXR::Timebase::GetMilliseconds()});
  }

  /**
   * @brief 只保存长度正确的最新帧及其到达时间。标准帧和 ID 由 LibXR 筛选。
   *        LibXR filters type and ID. Timestamp only frames of the expected length.
   */
  static void RxCallback(bool, BoardLink* link, const Frame& frame)
  {
    if (frame.dlc != (link->role_ == Role::CHASSIS ? sizeof(Payload) : 0))
    {
      ++link->stats_.invalid;
      return;
    }
    link->inbox_.Store({frame, LibXR::Timebase::GetMilliseconds()});
  }

  /**
   * @brief 两板共用 2 ms 通信周期，只有新指令触发应答。
   *        Run both roles every 2 ms. Only new commands elicit replies.
   */
  static void ThreadFunction(BoardLink* link)
  {
    auto last_time = LibXR::Timebase::GetMilliseconds();

    while (true)
    {
      const bool received = link->Update();
      link->CheckLink(received);

      if (link->role_ == Role::GIMBAL)
      {
        link->UpdateTopic();
        link->Pack();
        link->Send();
      }
      else
      {
        link->Unpack();
        link->Publish();
        link->SendAck(received);
      }

      link->thread_.SleepUntil(last_time, PERIOD_MS);
    }
  }

  bool Update()
  {
    Sample<Frame> sample{};
    if (!inbox_.LoadLatest(sample))
    {
      return false;
    }
    rx_ = sample.value;
    last_rx_ = sample.time;
    return true;
  }

  void CheckLink(bool received)
  {
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    online_ = (received || online_) && now - last_rx_ < TIMEOUT_MS;
  }

  /**
   * @brief 两路输入独立计时。同值重发会续期，读取旧值不会续期。
   *        Age each input separately. Only a publication renews its timestamp.
   */
  void UpdateTopic()
  {
    const bool control_updated = control_input_.LoadLatest(control_);
    const bool yaw_updated = yaw_input_.LoadLatest(yaw_);
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    control_fresh_ = (control_updated || control_fresh_) && now - control_.time < TIMEOUT_MS;
    yaw_fresh_ = (yaw_updated || yaw_fresh_) && now - yaw_.time < TIMEOUT_MS;
  }

  static bool InRange(float value)
  {
    return value >= -3.2768f && value <= 3.2767f;
  }

  /**
   * @brief 云台板每周期生成一帧。未建链、输入过期或无法编码时发送全零 RELAX。
   *        Build one frame per period. Missing, expired or invalid data yields RELAX.
   */
  void Pack()
  {
    Payload payload{};
    if (online_ && control_fresh_ && yaw_fresh_)
    {
      const auto& cmd = control_.value;
      if (cmd.mode <= Mode::ROTOR && InRange(cmd.vx) && InRange(cmd.vy) &&
          InRange(cmd.wz) && std::isfinite(yaw_.value))
      {
        if (cmd.mode != Mode::RELAX)
        {
          payload.vx = static_cast<int16_t>(std::lround(cmd.vx * SCALE));
          payload.vy = static_cast<int16_t>(std::lround(cmd.vy * SCALE));
          payload.wz = static_cast<int16_t>(std::lround(cmd.wz * SCALE));
        }
        const float angle = std::remainder(yaw_.value, TURN);
        const auto ticks = std::lround(angle * (YAW_STEPS / TURN));
        payload.yaw_mode = (static_cast<uint16_t>(cmd.mode) << YAW_BITS) |
                           (ticks & (YAW_STEPS - 1));
      }
      else
      {
        ++stats_.invalid;
      }
    }
    std::memcpy(tx_.data, &payload, sizeof(payload));
  }

  /**
   * @brief 底盘板还原有符号角度。超时清空整个目标，RELAX 只保留有效角度。
   *        Recover signed yaw. On timeout clear the whole target, including yaw.
   */
  void Unpack()
  {
    chassis_data_ = {};
    if (!online_)
    {
      return;
    }

    Payload payload{};
    std::memcpy(&payload, rx_.data, sizeof(payload));
    chassis_data_.mode = static_cast<Mode>(payload.yaw_mode >> YAW_BITS);
    int ticks = payload.yaw_mode & (YAW_STEPS - 1);
    if (ticks >= YAW_STEPS / 2)
    {
      ticks -= YAW_STEPS;
    }
    chassis_data_.yaw = ticks * (TURN / YAW_STEPS);
    if (chassis_data_.mode != Mode::RELAX)
    {
      chassis_data_.vx = payload.vx / SCALE;
      chassis_data_.vy = payload.vy / SCALE;
      chassis_data_.wz = payload.wz / SCALE;
    }
  }

  void Publish() { chassis_topic_.Publish(chassis_data_); }

  void SendAck(bool received)
  {
    if (received && online_)
    {
      Send();
    }
  }

  void Send()
  {
    switch (can_.AddMessage(tx_))
    {
      case LibXR::ErrorCode::OK:
        ++stats_.queued;
        break;
      case LibXR::ErrorCode::FULL:
        ++stats_.full;
        break;
      default:
        ++stats_.failed;
        break;
    }
  }

  LibXR::CAN& can_;
  const Role role_;
  uint32_t pending_stack_depth_;
  LibXR::Thread thread_;
  LibXR::CAN::ErrorState can_error_{};
  Counters stats_{};

  Snapshot<Frame> inbox_{Sample<Frame>{}};
  Frame rx_{}, tx_{};
  std::atomic<uint32_t> last_rx_{0};
  std::atomic<bool> online_{false};

  Snapshot<Control> control_input_{Sample<Control>{}};
  Snapshot<float> yaw_input_{Sample<float>{}};
  Sample<Control> control_{};
  Sample<float> yaw_{};
  bool control_fresh_ = false;
  bool yaw_fresh_ = false;

  LibXR::Topic chassis_topic_;
  ChassisData chassis_data_{};
};

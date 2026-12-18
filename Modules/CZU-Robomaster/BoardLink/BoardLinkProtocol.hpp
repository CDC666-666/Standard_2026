#pragma once

#include <cstdint>

// Stage A uses independent IDs. No heartbeat can be mistaken for a control frame.
namespace BoardLinkProtocol
{
enum class Role : uint8_t
{
  GIMBAL = 1,
  CHASSIS = 2
};

inline constexpr uint32_t PERIOD_MS = 2;
inline constexpr uint32_t TIMEOUT_MS = 20;
inline constexpr uint8_t DLC = 8;

//自动判断对方角色和 CAN ID
constexpr Role Peer(Role role)
{
  return role == Role::GIMBAL ? Role::CHASSIS : Role::GIMBAL;
}
//分配 CAN ID
constexpr uint32_t Id(Role role)
{
  return role == Role::GIMBAL ? 0x110U : 0x111U;
}

//心跳数据结构体
struct Heartbeat
{
  uint16_t sequence;  //当前发送的数据序号
  uint16_t echo;      //收到的对方数据序号
  bool echo_valid;
  bool online;
};

// CAN 帧格式 编码
inline void Encode(Role sender, Heartbeat beat, uint8_t (&data)[DLC])
{
  data[0] = 0x42;
  data[1] = 1;
  data[2] = static_cast<uint8_t>(sender);
  data[3] = (beat.echo_valid ? 1U : 0U) | (beat.online ? 2U : 0U);
  data[4] = static_cast<uint8_t>(beat.sequence);
  data[5] = static_cast<uint8_t>(beat.sequence >> 8);
  data[6] = static_cast<uint8_t>(beat.echo);
  data[7] = static_cast<uint8_t>(beat.echo >> 8);
}

//解码
inline bool Decode(Role receiver, uint32_t id, uint8_t dlc, const uint8_t* data, Heartbeat& beat)
{
  const Role sender = Peer(receiver);
  if (id != Id(sender) || dlc != DLC || data[0] != 0x42 || data[1] != 1 ||
      data[2] != static_cast<uint8_t>(sender) || (data[3] & 0xFCU) != 0)
  {
    return false;
  }
  beat.sequence = static_cast<uint16_t>(data[4] | (data[5] << 8));
  beat.echo = static_cast<uint16_t>(data[6] | (data[7] << 8));
  beat.echo_valid = (data[3] & 1U) != 0;
  beat.online = (data[3] & 2U) != 0;
  return true;
}

//通信状态管理
class Link
{
 public:
  Heartbeat Outgoing() const
  {
    return {next_seq_, peer_seq_, peer_seen_, online_};
  }
  //记录发送历史
  void Queued(uint32_t now)
  {
    sent_[next_seq_ % HISTORY] = {now, next_seq_, true};
    ++next_seq_;
  }

  void Poll(uint32_t now)
  {
    if (peer_seen_ && now - last_rx_ms_ >= TIMEOUT_MS)
    {
      peer_seen_ = false;
      peer_online_ = false;
    }
    if (proofs_ && (!peer_seen_ || now - last_proven_tx_ms_ >= TIMEOUT_MS))
    {
      proofs_ = 0;
      online_ = false;
    }
  }
  //接收处理
  void Receive(Heartbeat beat, uint32_t arrival, uint32_t now)
  {
    Poll(now);
    if (now - arrival >= TIMEOUT_MS || (peer_seen_ && !Newer(beat.sequence, peer_seq_)))
    {
      ++rejected_;
      return;
    }
    peer_seq_ = beat.sequence;
    peer_seen_ = true;
    peer_online_ = beat.online;
    last_rx_ms_ = arrival;
    ++rx_updates_;

    const auto& tx = sent_[beat.echo % HISTORY];
    if (!beat.echo_valid || !tx.valid || tx.sequence != beat.echo ||
        arrival - tx.time_ms >= TIMEOUT_MS || now - tx.time_ms >= TIMEOUT_MS ||
        (proofs_ && !Newer(beat.echo, last_echo_)))
    {
      return;
    }
    last_echo_ = beat.echo;
    last_proven_tx_ms_ = tx.time_ms;
    if (proofs_ < 2)
    {
      ++proofs_;
    }
    online_ = proofs_ == 2;
  }

  bool Online() const { return online_; }
  uint32_t LastProvenTxMs() const { return last_proven_tx_ms_; }

 private:
  static bool Newer(uint16_t value, uint16_t previous)
  {
    const auto delta = static_cast<uint16_t>(value - previous);
    return delta != 0 && delta < 0x8000U;
  }

  struct Transmission
  {
    uint32_t time_ms;
    uint16_t sequence;
    bool valid;
  };
  static constexpr unsigned HISTORY = 16;
  static_assert(HISTORY * PERIOD_MS >= TIMEOUT_MS);
  Transmission sent_[HISTORY]{};
  uint32_t last_rx_ms_ = 0;
  uint32_t last_proven_tx_ms_ = 0;
  uint32_t rx_updates_ = 0;
  uint32_t rejected_ = 0;
  uint16_t next_seq_ = 0;
  uint16_t peer_seq_ = 0;
  uint16_t last_echo_ = 0;
  uint8_t proofs_ = 0;
  bool peer_seen_ = false;
  bool peer_online_ = false;
  bool online_ = false;
};
}  // namespace BoardLinkProtocol

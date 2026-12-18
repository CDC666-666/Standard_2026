#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 双板 CAN 心跳与链路监测 / Inter-board CAN heartbeat and link monitoring
depends: []
=== END MANIFEST === */
// clang-format on

#include <atomic>
#include <cstdint>

#include "BoardLinkProtocol.hpp"
#include "can.hpp"
#include "latest_snapshot.hpp"
#include "libxr.hpp"
#include "thread.hpp"
#include "timebase.hpp"

class BoardLink
{
 public:
  BoardLink(LibXR::CAN& can_bus,
            BoardLinkProtocol::Role role = BoardLinkProtocol::Role::GIMBAL,
            uint32_t task_stack_depth = 2048)
      : can_(can_bus), role_(role)
  {
    const uint32_t peer_id = BoardLinkProtocol::Id(BoardLinkProtocol::Peer(role_));
    auto callback = LibXR::CAN::Callback::Create(
        [](bool, BoardLink* self, const LibXR::CAN::ClassicPack& pack)
        {
          Sample sample{};
          if (!BoardLinkProtocol::Decode(self->role_, pack.id, pack.dlc, pack.data, sample.beat))
          {
            self->rx_invalid_.fetch_add(1, std::memory_order_relaxed);
            return;
          }
          sample.arrival_ms = LibXR::Timebase::GetMilliseconds();
          self->rx_.Store(sample);
        },
        this);
    can_.Register(callback, LibXR::CAN::Type::STANDARD, LibXR::CAN::FilterMode::ID_RANGE,
                  peer_id, peer_id);
    thread_.Create(this, Run, "BoardLink", task_stack_depth, LibXR::Thread::Priority::MEDIUM);
  }

  // A stalled heartbeat task must not leave a permanently true status.
  bool Online() const
  {
    if (!online_.load(std::memory_order_acquire))
    {
      return false;
    }
    const uint32_t sent = proven_tx_ms_.load(std::memory_order_relaxed);
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    return now - sent < BoardLinkProtocol::TIMEOUT_MS;
  }

  // XRobot monitor runs independently of the 2 ms heartbeat task.
  void OnMonitor() { can_.GetErrorState(can_error_); }

 private:
  struct Sample
  {
    BoardLinkProtocol::Heartbeat beat;
    uint32_t arrival_ms;
  };

  static void Run(BoardLink* self)
  {
    auto wakeup = LibXR::Timebase::GetMilliseconds();
    for (;;)
    {
      self->Step();
      LibXR::Thread::SleepUntil(wakeup, BoardLinkProtocol::PERIOD_MS);
    }
  }

  void Step()
  {
    Sample sample{};
    const bool updated = rx_.LoadLatest(sample);
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    if (updated)
    {
      link_.Receive(sample.beat, sample.arrival_ms, now);
    }
    else
    {
      link_.Poll(now);
    }
    proven_tx_ms_.store(link_.LastProvenTxMs(), std::memory_order_relaxed);
    online_.store(link_.Online(), std::memory_order_release);

    LibXR::CAN::ClassicPack tx{};
    tx.type = LibXR::CAN::Type::STANDARD;
    tx.id = BoardLinkProtocol::Id(role_);
    tx.dlc = BoardLinkProtocol::DLC;
    BoardLinkProtocol::Encode(role_, link_.Outgoing(), tx.data);
    const auto result = can_.AddMessage(tx);
    if (result == LibXR::ErrorCode::OK)
    {
      link_.Queued(now);
      ++tx_queued_;
    }
    else if (result == LibXR::ErrorCode::FULL)
    {
      ++tx_full_;
    }
    else
    {
      ++tx_failed_;
    }
  }

  LibXR::CAN& can_;
  const BoardLinkProtocol::Role role_;
  LibXR::Thread thread_;
  LibXR::LatestSnapshot<Sample> rx_{Sample{}};
  BoardLinkProtocol::Link link_{};
  std::atomic<uint32_t> proven_tx_ms_{0};
  std::atomic<bool> online_{false};
  std::atomic<uint32_t> rx_invalid_{0};
  uint32_t tx_queued_ = 0;
  uint32_t tx_full_ = 0;
  uint32_t tx_failed_ = 0;
  LibXR::CAN::ErrorState can_error_{};
};

# BoardLink

双板 CAN 心跳与链路监测 / Inter-board CAN heartbeat and link monitoring

## 1. 模块作用 / Purpose

BoardLink 在云台板和底盘板之间交换 CAN 心跳。每块板发送自己的心跳序号，同时回显最近收到的对端序号。通过检查回显，本端可以判断对方是否也收到了自己的心跳。

- `Online()` 返回本端的双向在线判定结果。
- `OnMonitor()` 读取 CAN 控制器的错误状态。独立的心跳线程负责收发和在线判定。

模块只用于链路诊断，不发送运动指令，也不负责失联停车。

BoardLink exchanges CAN heartbeats between the gimbal and chassis boards. Each board sends its own sequence number and echoes the latest sequence number received from its peer. The echo lets each board check whether its peer also received its heartbeats.

- `Online()` returns the local assessment of two-way connectivity.
- `OnMonitor()` reads the CAN controller error state. A dedicated thread handles heartbeats and checks connectivity.

The Module provides link diagnostics only. It sends no motion commands and does not stop the robot on link loss.

## 2. 通信协议 / Protocol

| 项目 | 约定 |
| --- | --- |
| CAN 类型 | Classic CAN |
| 帧格式 | 11 位标准数据帧 |
| 数据长度 | 8 字节 |
| 字节序 | 小端 |
| 发送周期 | 每端 2 ms（500 Hz） |
| 云台板 → 底盘板 | `0x110` |
| 底盘板 → 云台板 | `0x111` |

两端使用相同的心跳帧格式，偏移从 0 开始。

| 偏移 | 字段 | 类型 | 含义 |
| ---: | --- | --- | --- |
| 0 | 帧标识 | `uint8_t` | 固定为 `0x42` |
| 1 | 协议版本 | `uint8_t` | 固定为 `0x01` |
| 2 | 发送端角色 | `uint8_t` | 云台板为 `0x01`，底盘板为 `0x02` |
| 3 | 状态标志 | `uint8_t` | `bit0` 为 `echo_valid`，`bit1` 为发送端的 `online`，其余位为 0 |
| 4 | `sequence` | `uint16_t` | 本端序号，从 0 开始，每次发送成功入队后加 1 |
| 6 | `echo` | `uint16_t` | 最近接受的对端序号，仅在 `echo_valid` 置位时有效 |

云台板尚未收到对端心跳时，首帧为 `0x110`，数据为 `42 01 01 00 00 00 00 00`。稳定双向通信时，两端的字节 3 均为 `0x03`，序号和回显随帧更新。序号从 `65535` 回绕到 `0`，在 500 Hz 下约每 131 秒回绕一次。

| Item | Convention |
| --- | --- |
| CAN type | Classic CAN |
| Frame format | Standard data frame with an 11-bit identifier |
| Data length | 8 bytes |
| Byte order | Little endian |
| Transmit period | 2 ms per board (500 Hz) |
| Gimbal → chassis | `0x110` |
| Chassis → gimbal | `0x111` |

Both boards use the same heartbeat format. Byte offsets start at 0.

| Offset | Field | Type | Meaning |
| ---: | --- | --- | --- |
| 0 | Frame marker | `uint8_t` | Fixed at `0x42` |
| 1 | Protocol version | `uint8_t` | Fixed at `0x01` |
| 2 | Sender role | `uint8_t` | `0x01` for the gimbal board, `0x02` for the chassis board |
| 3 | Flags | `uint8_t` | `bit0` is `echo_valid`, `bit1` is the sender's `online` state. All other bits are zero. |
| 4 | `sequence` | `uint16_t` | Local sequence number, initially 0. Increments after each successful enqueue. |
| 6 | `echo` | `uint16_t` | Latest accepted peer sequence number, valid only when `echo_valid` is set |

If the gimbal board has yet to receive a heartbeat, its first frame has ID `0x110` and payload `42 01 01 00 00 00 00 00`. During stable two-way communication, byte 3 is `0x03` on both boards and the sequence and echo values advance. The sequence number wraps from `65535` to `0` about every 131 seconds at 500 Hz.

## 3. 在线判定 / Online Detection

模块启动时处于离线状态。接收回调检查帧类型、ID、数据长度、帧标识、版本、角色和保留位，记录本地接收时间，通过 `LibXR::LatestSnapshot` 将最新的有效心跳交给线程。线程可能跳过中间帧，仅凭序号跳变无法确定总线丢帧。

- 本端保存最近 16 次成功入队的序号和时间。对端序号须向前推进，且两次递增的有效回显各自匹配距今不足 20 ms 的本端入队记录，`Online()` 才返回 `true`。
- 从最近一次得到有效回显的本端心跳入队时刻算起，满 20 ms 后 `Online()` 返回 `false`。重复、倒序或过期的回显不会延长在线时间。
- 连续 20 ms 未接受新的对端心跳时，模块清除对端序号基准，允许对端重启后从 0 重新计数。协议没有跨重启的会话号，执行器控制需另行检查指令时效并处理重新使能。

The Module starts offline. The receive callback checks the frame type, ID, length, marker, version, role and reserved bits. It records the local arrival time and passes the latest valid heartbeat to the thread through `LibXR::LatestSnapshot`. The thread can skip intermediate samples, so a sequence gap alone does not establish CAN frame loss.

- Each board records the sequence number and time of the last 16 heartbeats it queued. The peer sequence must advance. Two advancing echoes must each match a local frame queued less than 20 ms ago before `Online()` returns `true`.
- `Online()` returns `false` once 20 ms have elapsed since the board queued the most recently echoed heartbeat. Duplicate, out-of-order and stale echoes do not extend this deadline.
- After 20 ms without a new accepted peer heartbeat, the Module clears the peer sequence baseline so a restarted peer can resume at 0. The protocol has no session identifier across restarts. Actuator control must check command freshness and handle re-enabling separately.

## 4. 构造接口 / Constructor

```cpp
BoardLink(LibXR::CAN& can_bus,
          BoardLinkProtocol::Role role = BoardLinkProtocol::Role::GIMBAL,
          uint32_t task_stack_depth = 2048);
```

依赖参数

- `can_bus` 为 BSP 通过 `XR_REGISTER` 注册的 `LibXR::CAN` 对象。构造时根据本端角色注册对端标准帧 ID 的接收回调。

配置参数

- `role` 指定本端角色，默认 `BoardLinkProtocol::Role::GIMBAL`。底盘板使用 `BoardLinkProtocol::Role::CHASSIS`。
- `task_stack_depth` 指定心跳线程栈大小，默认 2048 字节。线程优先级为 `LibXR::Thread::Priority::MEDIUM`。

Dependencies

- `can_bus` is the `LibXR::CAN` object registered by the BSP with `XR_REGISTER`. The constructor registers a receive callback for the peer's standard frame ID based on the local role.

Configuration parameters

- `role` selects the local role and defaults to `BoardLinkProtocol::Role::GIMBAL`. Use `BoardLinkProtocol::Role::CHASSIS` on the chassis board.
- `task_stack_depth` sets the heartbeat thread stack size in bytes and defaults to 2048. The thread runs at `LibXR::Thread::Priority::MEDIUM`.

## 5. Topic

无 / None

## 6. 配置示例 / Configuration Example

云台板的应用 YAML 如下。`can_bus` 填写 BSP 注册的 CAN 名称。底盘板将 `role` 改为 `BoardLinkProtocol::Role::CHASSIS`，两块板分别生成固件。`monitor_sleep_ms` 控制 XRobot 调用 `OnMonitor()` 的间隔，心跳周期由 `BoardLinkProtocol::PERIOD_MS` 决定。

The following application YAML configures the gimbal board. Set `can_bus` to a CAN name registered by the BSP. Change `role` to `BoardLinkProtocol::Role::CHASSIS` for the chassis board and generate each image separately. The `monitor_sleep_ms` setting controls how often XRobot calls `OnMonitor()`. The heartbeat period is set by `BoardLinkProtocol::PERIOD_MS`.

```yaml
modules:
  - module: CZU-Robomaster/BoardLink
    id: board_link
    args:
      - can_bus: can3
      - role: BoardLinkProtocol::Role::GIMBAL
      - task_stack_depth: 2048
settings:
  monitor_sleep_ms: 100
```

## 7. 依赖与硬件 / Dependencies and Hardware

模块使用 XRobot Manifest V2，依赖 LibXR 的线程、时基、CAN 回调及 `LatestSnapshot`，无其他 XRobot 模块依赖。

两块板的 CAN 接口须使用相同的波特率。MC02 示例使用 CAN3，波特率为 1 Mbit/s。双方每秒合计发送 1000 帧，按每帧 120 bit 估算约占总线带宽的 12%。实际负载受位填充、重传和调度影响。阶段 A 仅发送心跳，`0x101`～`0x105` 预留给后续数据。

The Module uses XRobot Manifest V2 and requires LibXR threads, timekeeping, CAN callbacks and `LatestSnapshot`. It has no other XRobot Module dependencies.

Both CAN interfaces must use the same bit rate. The MC02 example uses CAN3 at 1 Mbit/s. Together the boards send 1,000 frames per second. At an estimated 120 bits per frame, they use about 12% of the bus capacity. Actual load depends on bit stuffing, retransmissions and scheduling. Stage A sends only heartbeats and reserves IDs `0x101` through `0x105` for future data.

MC02 已内置模块源码，无需重复安装。在新 BSP 中使用 XRobot 下载和管理模块时，可在工程根目录执行以下命令。已添加 [CZU 模块源](https://github.com/CDC666-666/czu-robomaster-modules) 时跳过第一行。

For a new BSP where XRobot manages module checkouts, run the following commands from the project root. Skip the first command if the [CZU module source](https://github.com/CDC666-666/czu-robomaster-modules) is already configured. MC02 already includes the module sources.

```sh
xrobot source add-source https://raw.githubusercontent.com/CDC666-666/czu-robomaster-modules/main/index.yaml --priority 0
xrobot module add CZU-Robomaster/BoardLink@main
xrobot setup
```

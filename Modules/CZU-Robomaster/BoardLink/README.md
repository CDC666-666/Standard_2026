# BoardLink

`CZU-Robomaster/BoardLink` 是基于 LibXR 的 XRobot 双板 CAN 心跳模块。两端交换发送序号和回显序号，区分单向接收和双向在线。模块仅提供链路诊断，不发送运动指令，也不负责失联停车。

## 接入 XRobot

在 BSP 根目录执行以下命令。已添加过 [CZU 模块源](https://github.com/CDC666-666/czu-robomaster-modules) 时跳过第一行。

~~~sh
xrobot source add-source https://raw.githubusercontent.com/CDC666-666/czu-robomaster-modules/main/index.yaml --priority 0
xrobot module add CZU-Robomaster/BoardLink@main
xrobot setup
~~~

在上板的应用 YAML 中配置如下实例。下板将角色改为 `BoardLinkProtocol::Role::CHASSIS`。两块板的固件需要分别生成。示例使用 BSP 已注册的 `can3`，两端波特率需一致。

~~~yaml
modules:
  - module: CZU-Robomaster/BoardLink
    id: board_link
    args:
      - can_bus: can3
      - role: BoardLinkProtocol::Role::GIMBAL
      - task_stack_depth: 2048
settings:
  monitor_sleep_ms: 100
~~~

## 接口与诊断

- XRobot Manifest V2，无额外模块依赖，无 Topic。需要支持线程、CAN 回调和 LatestSnapshot 的 LibXR。
- 构造参数依次为 `LibXR::CAN& can_bus`、`BoardLinkProtocol::Role role`（默认 GIMBAL）、`uint32_t task_stack_depth`（默认 2048 字节）。
- `Online()` 返回当前双向确认状态。心跳线程独立运行，XRobot 的 `OnMonitor()` 只采样 CAN 控制器错误状态。
- 云台板发送 `0x110`，底盘板发送 `0x111`。正常通信时两端第 4 字节均为 `0x03`。观察序号和回显是否推进，断开一端后检查另一端在线状态，恢复后再次检查双向回显。

## 心跳协议 v1

CAN3 使用经典 CAN、1 Mbit/s、11 位标准数据帧、DLC 8。两端各以 2 ms 为目标周期发送，合计 1000 帧/s。按每帧 120 bit 估算约占 12%，实值受位填充、重传和调度影响。0x101～0x105 留给后续数据，本阶段不发送。

| 字节 | 含义 |
| --- | --- |
| 0 | 固定 0x42 |
| 1 | 版本 0x01 |
| 2 | 发送端，云台 0x01，底盘 0x02 |
| 3 | bit0 表示回显有效，bit1 表示发送端已确认双向在线，其余为零 |
| 4～5 | 本端心跳序号，uint16 小端，成功入队后加一 |
| 6～7 | 最近接收的对端序号，uint16 小端，仅 bit0 置位时有效 |

云台板首帧在尚未收到对端数据时为 0x110 / 42 01 01 00 00 00 00 00。正常双向在线后两端字节 3 均应为 03。序号每 65536 次成功入队回绕，500 Hz 时约 131 秒。

接收中断按标准帧、ID、DLC、魔数、版本、角色和保留位过滤，记录本地到达时刻，通过 LibXR::LatestSnapshot 交给心跳线程。线程只取最新值，跳号不能直接解释为总线丢帧。控制器 ACK、发送入队成功或对端自报在线均不能单独判定链路正常。

本端记录最近 16 次入队的序号和本地时间。对端序号须向前推进，两个递增回显须对应本端距今不足 20 ms 的入队记录，才置在线。重复、倒序或过期数据不能延长确认时间。以最后一次得到回显的本地发送时刻为准，满 20 ms 判离线。接收超时后重新建立序号基准，允许对端重启。没有跨重启的会话号，在线标志仅用于通信诊断，后续接入执行器需另做命令时效检查和重新使能。

# BoardLink

[BoardLink.hpp](BoardLink.hpp) 在 CAN3 上用一帧传输同一周期的底盘运动量、模式和 Yaw 相对角。两块板共用一份代码，通信线程周期为 2 ms。**新旧报文布局不兼容，两块板需同步升级。**

| 板子 | 本地 Topic | CAN3 |
| --- | --- | --- |
| [云台板](../../../User/RobotConfig/helm_gimbal.yaml) | 订阅 `board_link_control`（`BoardLink::Control`）和 `yawmotor_angle`（`float`，rad） | 每周期发送 `0x101`，接收 `0x102` |
| [底盘板](../../../User/RobotConfig/helm_chassis.yaml) | 每周期只发布 `chassis_control`（`BoardLink::ChassisData`） | 接收 `0x101`，只对新到且未过期的指令回复 `0x102` |

目前两份配置用于通信联调。上板装配了 Yaw DMMotor 和 BoardLink，尚无控制和角度发布者。下板只装配 BoardLink，尚未接入 Helm。仅使用这两份配置时，两板可通过全零 `RELAX` 指令和应答建链。

## 报文

使用经典 CAN 标准数据帧。指令 `0x101` 固定 8 字节，按小端顺序编码。

| 字节 | 内容 | 编码 |
| --- | --- | --- |
| B0～1 | vx | 有符号 16 位，乘 10000 后四舍五入 |
| B2～3 | vy | 同上 |
| B4～5 | wz | 同上 |
| B6 和 B7 的低 6 位 | yaw | 一圈 16384 格，零点对应码值 0，解码范围为 [−π, π) |
| B7 的高 2 位 | mode | 0 RELAX、1 INDEPENDENT、2 FOLLOW、3 ROTOR |

Yaw 先按一圈取余，再按最近角度格编码，分辨率约 0.02197°。例如 `vx=0.3, vy=-0.5, wz=0.125, mode=FOLLOW, yaw=π/2` 编码为 `B8 0B 78 EC E2 04 00 90`。主动指令 `RELAX` 的三个运动量清零，保留有效角度。

应答 `0x102` 是 **DLC 为 0 的标准数据帧**。包括 `RELAX` 在内，每个周期至多对最新一条有效指令应答一次。协议没有在线位、独立心跳、序号匹配或额外角度帧。Yaw 电机的控制和反馈由上板 DMMotor 在同一条 CAN3 上直接收发。

## 本地接口

上板控制模块按实际控制源状态发布目标。即使摇杆不动，也应定期发布仍然有效的目标。

```cpp
static auto control = LibXR::Topic::CreateTopic<BoardLink::Control>("board_link_control");
BoardLink::Control target{.vx = 0.3f, .vy = -0.5f, .wz = 0.125f,
                          .mode = BoardLink::Mode::FOLLOW};
control.Publish(target);
```

[Gimbal](../../QDU-Robomaster/Gimbal/Gimbal.hpp#L289) 负责从 Yaw 反馈角度中减去机械零点，发布 `yawmotor_angle`。两路输入各使用一个发布上下文。下板控制模块可按下面的方式订阅完整目标，订阅和首次等待在控制循环之前完成。

```cpp
LibXR::Topic::ASyncSubscriber<BoardLink::ChassisData> sub("chassis_control");
sub.StartWaiting();

// 在底盘控制循环中读取。
if (sub.Available())
{
  const auto target = sub.GetData();
  sub.StartWaiting();
  // 同一份 target 提供 vx、vy、wz、mode 和 yaw。
}
```

接入 [Helm](../../QDU-Robomaster/Chassis/Helm.hpp#L96) 时按模式名称映射。Helm 的 ROTOR、FOLLOW 顺序与线上编码相反，不能直接转换枚举数值。控制模块还应监测本地 Topic 是否停止更新。BoardLink 线程停止时，无法再主动发布失控目标。

## 周期与保护

- CAN 和输入 Topic 回调用 `LatestSnapshot` 保存最新样本与本地到达时间。首次 `OnMonitor()` 启动通信线程，后续监测 CAN 错误。发送调用 LibXR 的 `AddMessage()`，每帧只尝试入队一次。
- 上板先 `Update()`、`CheckLink()`，再 `UpdateTopic()`、`Pack()`、`Send()`。应答、运动目标、角度任一路未到或年龄达到 20 ms，均发送全零 `RELAX`。运动量超出 −3.2768～3.2767、模式无效或输入非有限时同样回退到全零。
- 下板先更新并检查链路，再 `Unpack()`、`Publish()`、`SendAck()`。未收到指令或距最后一帧已达 20 ms 时，每周期发布全零 `RELAX`，停止应答。收到新鲜指令即可恢复。
- `Online()` 仅反映本板最近一次已处理的 CAN 接收是否仍有效。一次短暂中断如果在下次线程运行前已经恢复，最新快照可能覆盖这段空档。连续收到相同值也会刷新时间，数据源需要自行识别遥控器和电机掉线。

[主机测试](../../../../Other/tests/BoardLink/boardlink_test.cpp) · [构建与测试](../../../开发日志.md#boardlink-build) · [台架验收](../../../开发日志.md#boardlink-bench)

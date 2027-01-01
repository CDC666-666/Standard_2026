# RGMotor

`CZU-Robomaster/RGMotor` 是面向 RG SP4310-10 的 XRobot CAN 驱动，沿用 DMMotor 的构造方式和 [Motor](https://github.com/QDU-Robomaster/Motor) 接口。使用 Manifest V2，依赖 `QDU-Robomaster/Motor@same-or-dev`、支持 CAN 和 LatestSnapshot 的 LibXR 以及 C++20。

**实机兼容性待验证。** 本实现依据《自定义 CAN 通信协议 V3.09b0》第 2、6–8、13–16、20–24 页编写。型号和 CAN 铭牌无法确认固件使用该协议。默认配置不注册 CAN 回调，也不发送指令。请在独立台架上核对驱动板的协议版本、地址和电流限制后再启用。

## 接入 XRobot

在 BSP 根目录执行以下命令。已经配置过的模块源可以跳过，保留项目已有的 QDU 源版本。

~~~sh
xrobot source add-source https://raw.githubusercontent.com/CDC666-666/czu-robomaster-modules/main/index.yaml --priority 0
xrobot source add-source https://qdu-robomaster.github.io/qdu-future-modules/index.yaml --priority 0
xrobot module add CZU-Robomaster/RGMotor@main
xrobot setup
~~~

下面的应用 YAML 假定 BSP 已注册 `can2`。已有应用只需把实例加入原有的 `modules` 列表，保留应用自己的 `settings`。添加依赖不会自动创建实例。

~~~yaml
modules:
  - module: CZU-Robomaster/RGMotor
    id: rg_motor
    args:
      - can_bus: can2
      - param:
          model: RGMotor::Model::MOTOR_SP4310_10
          reverse: false
          can_id: 1
          protocol_confirmed: false
          current_limit_a: 0.0
          timeout_ms: 50
settings:
  monitor_sleep_ms: 100
~~~

- `can_bus`、`can_id`、`reverse` 按实物配置。地址范围 1 至 254，普通命令使用 `0x100 | can_id`，MIT 使用 `0x500 | can_id`，接收标准帧 ID 为 `can_id`。检查三个 ID 与同总线上其他节点的占用情况。
- `protocol_confirmed` 仅在驱动板固件和手册匹配时设为 `true`。手册第 4 页的版本应答包含硬件、应用软件和 CAN 协议版本。铭牌 V1.0 不能用来填写协议版本。
- `current_limit_a` 为电流模式下归一化输入 1 对应的安培数。按电机、驱动和机构允许值选取。有效配置范围为 0.001 至 32.767 A，超出范围或设为 0 时保持静默。A4 的有符号毫安字段可表示的正上限为 32.767 A，实物额定值另查。此项只缩放 `MODE_CURRENT`，其他模式的保护限值取决于驱动板设置。
- `timeout_ms` 用于判断运动反馈、故障状态和下发指令是否过期，并写入驱动板易失的通信超时参数。软件最小值 10 ms，默认 50 ms。实际值须覆盖调度与总线延迟。


## 与控制模块配合

`RGMotor` 继承 `Motor`，可传给接受 `Motor&` 的控制模块。只接受 `RMMotor&` 的构造函数无法通过改 YAML 换成 RG 电机。换型时还需核对反馈轴、减速比、扭矩阈值及控制器参数。

## 驱动行为

一个控制任务串行调用 `Update()`、`GetFeedback()`、`Enable()` 与 `Control()`。CAN 回调仅校验并保存带接收时间的快照。初始化期间保持停机，依次确认 CF 关闭输出、B0 力矩常数、F0 运控量程和 CD 超时回读。收到 A4 与 AE 后才能使能。启用配置后的首次 `Update()` 会发送 CF，请在协议、单机地址和接线已确认的独立台架上验证。

| Motor 模式 | 命令 | 输入 |
| --- | --- | --- |
| `MODE_CURRENT` | C0 | `velocity` 限于 [-1, 1]，乘以 `current_limit_a` 后按毫安发送 |
| `MODE_POSITION` | C2 | `position` 为绝对位置 rad，每圈 16384 计数，速度上限由驱动板设置 |
| `MODE_VELOCITY` | C1 | `velocity` 为 rad/s，线上单位 0.01 rpm |
| `MODE_TORQUE` | MIT | `torque` 为 N·m，Kp 和 Kd 为 0 |
| `MODE_MIT` | MIT | `position`、`velocity`、`kp`、`kd`、`torque`，位置、速度、力矩按 F0 实际量程编码 |

普通模式每隔至少 2 ms 查询一次 A4，返回单圈位置、转速、电流和温度。A4 速度为有符号 16 位，正上限 327.67 rpm。电流乘以 B0 力矩常数得到反馈扭矩。MIT 模式使用 F1 应答，切回普通模式前需要先失能，等待初始化完成再使能。反馈 `position` 使用 rad，`omega` 使用 rad/s，`velocity` 使用 rpm。驱动不再除减速比，由上层控制器按实际轴系换算一次。

`Enable()` 允许下发后续控制帧。`Disable()` 和 `Relax()` 请求自由态，等待停机确认。反馈过期、驱动故障或发送失败会撤销使能。故障恢复后需要重新使能。清故障和持久化设零由调用者在停机时显式请求。

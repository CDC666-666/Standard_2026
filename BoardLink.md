# BoardLink · CAN3 双板通信（阶段 A）

两块 MC02 各运行一个 BoardLink 实例，通过 CAN3 测试应用层双向通信。两份台架配置只创建通信模块，板级外设仍按原工程初始化。**固件没有电机控制、遥控转发、裁判转发或失联停车功能，不用于整车运行。**

机械约束已确定，后续 Yaw 4310 和拨弹电机均接在底盘板。阶段 A 没有分配电机 ID 或决定跨板闭环位置。

## 构建两份固件

测试和工具位于 MC02 仓库同级的 Other 目录，单独克隆 MC02 时需另行取得 Other。以下命令在 MC02 根目录运行，工具版本和 Python 环境见[工程说明](readme.md)。PowerShell 脚本优先使用 build/tooling-env 和 PATH 中的工具，也支持显式传入 -Python、-CMake、-Ninja。

~~~powershell
..\Other\tools\build_dual_board.ps1 -CheckOnly
..\Other\tools\build_dual_board.ps1 -Configuration Debug -Jobs 4
~~~

Release 将参数改为 -Configuration Release。构建脚本逐一选择 [helm_gimbal.yaml](User/RobotConfig/helm_gimbal.yaml) 和 [helm_chassis.yaml](User/RobotConfig/helm_chassis.yaml)，按角色分目录编译，校验配置标记与两份 BIN 的差异，并在正常完成或异常退出时还原原有生成文件。运行期间不要同时切换车型、用 IDE 编译或烧录。

使用本次构建成功后 build/dual/Debug/firmware/ 或 build/dual/Release/firmware/ 中的文件。每份均提供 ELF、HEX、BIN，另附 SHA256SUMS。原单板 build/Debug/MC02.elf 与本次双板产物用途不同。

| 固件文件名 | 所在板 | 发送 ID | 接收 ID |
| --- | --- | --- | --- |
| helm_gimbal | 云台板 | 0x110 | 0x111 |
| helm_chassis | 底盘板 | 0x111 | 0x110 |

## 模块来源

XRobot 模块 ID 为 `CZU-Robomaster/BoardLink`。见 [CZU 模块索引](https://github.com/CDC666-666/czu-robomaster-modules)、[独立源码仓库](https://github.com/CDC666-666/BoardLink) 和[本地协议说明](Modules/CZU-Robomaster/BoardLink/README.md)。模块在 `Modules/modules.yaml` 声明，具体版本由 `xrobot.lock` 固定。

MC02 沿用直接保存模块源码的构建方式，日常构建使用工程的 `cmake/generate_xrobot.py`。原生 XRobot 的 setup 要求模块目录为独立的 Git 仓库。升级依赖时在没有内置源码的干净副本中执行 setup，逐项核对锁文件后只同步目标模块。当前单板 helm_infantry.yaml 使用的四个光电开关参数是本地 Chassis 的扩展，直接用锁定的上游 Chassis 覆盖会导致构造参数校验失败。

## 台架验收

1. 两板分别使用对应固件，断电核对 CAN3 接头和板载终端。CAN_H 接 CAN_H，CAN_L 接 CAN_L，核对参考地与供电，避免并接两板电源输出。仅连接两板的 CAN3，不互连电机总线。
2. 分析仪以 1 Mbit/s 静默监听。检查上表两个 ID、DLC、字节 3、序号与回显。分别统计稳定运行时的发送频率，并观察至少一次序号回绕。
3. 停止一端发送，观察另一端本地在线状态在超时后清零。物理断开时硬件可能积压重发，分析仪看到的旧帧不能代替本地状态。重连后检查两个方向均重新获得新回显。再分别重启上、下板。
4. Debug ELF 内查看 XRobotMain 的静态实例 board_link。link_.online_ 是最近一次任务判定，link_.peer_seen_ 表示近期收到新序号，link_.peer_online_ 为对端报告。tx_queued_、tx_full_、tx_failed_ 分别表示成功入队、队列满、其他错误。rx_invalid_ 统计匹配 ID 后格式错误的帧，link_.rx_updates_ 和 link_.rejected_ 统计任务接受和丢弃的样本。can_error_ 每 100 ms 采样一次控制器错误状态，瞬态故障可能漏采。

## 主机测试

在 MC02 根目录用支持 C++20 的主机编译器运行。保留 assert，测试覆盖编解码、乱序、重复、过期、单向中断、断线重连、重启、序号和毫秒时间回绕。此测试不模拟 STM32 外设、FreeRTOS 调度或物理总线。

~~~powershell
New-Item -ItemType Directory -Force ../Other/build | Out-Null
g++ -std=c++20 -Wall -Wextra -Werror -pedantic ../Other/tests/BoardLink/heartbeat_test.cpp -o "../Other/build/boardlink-heartbeat-test.exe"
if ($LASTEXITCODE -eq 0) { & "../Other/build/boardlink-heartbeat-test.exe" }
~~~

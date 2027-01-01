# RoboMaster 2026 步兵控制固件 · MC02

本项目面向使用达妙 MC02（STM32H723VG）主控的 RoboMaster 步兵机器人。舵轮和全向轮两套车型共用一套 FreeRTOS 固件工程。LibXR 提供板级设备接口，XRobot 根据所选车型的 YAML 配置装配底盘、电机、惯性传感器、遥控接收和裁判通信等模块。

## 从哪里读起

| 想了解什么 | 从这里开始 |
| --- | --- |
| DT7 如何切换模式、回中和边走边折叠 | [整车控制方案（需求已确认，待实现）](开发日志.md#dt7-control) |
| 过洞步兵的机械结构、轮号、折叠约束和反馈含义 | [底盘 v2 机械说明](开发日志.md#mechanics) |
| 两种底盘各自装配哪些模块 | [舵轮步兵配置](User/RobotConfig/helm_infantry.yaml) · [全向轮步兵配置](User/RobotConfig/omni_infantry_3.yaml) |
| 双板 CAN3 单帧控制、14 位 Yaw 相对角与底盘话题 `chassis_control` | [BoardLink 接口、双板构建和验收](开发日志.md#boardlink) |
| 主控如何初始化并把外设交给应用 | [应用入口](User/app_main.cpp) · [LibXR 板级配置](User/libxr_config.yaml) |
| 哪些引脚、时钟和外设由 CubeMX 配置 | [MC02.ioc](MC02.ioc) |
| 如何查某个模块的实现及其来源版本 | [模块源码](Modules/) · [XRobot 锁文件](xrobot.lock) |

## 第一次构建

以下命令适用于 Windows PowerShell。从包含 `MC02.ioc` 的仓库根目录运行。准备好 Python、CMake 3.22 或以上版本、Ninja 和 Arm GNU Toolchain，并确保终端可以找到 `cmake`、`ninja` 和 `arm-none-eabi-gcc`。项目开发记录使用的 Arm 工具链版本为 15.2.rel1。

首次构建时，为工程创建独立的 Python 环境并安装锁定版本的生成工具。CMake 会自动查找这个位置的解释器。

```powershell
python -m venv build/tooling-env
& .\build\tooling-env\Scripts\python.exe -m pip install xrobot==1.0.1
```

下面以舵轮步兵为例。先检查配置，再显式选择车型，最后生成 Debug 固件。

```powershell
$env:PYTHONUTF8 = '1'
& .\build\tooling-env\Scripts\python.exe cmake/generate_xrobot.py --check
& .\build\tooling-env\Scripts\python.exe cmake/generate_xrobot.py -c User/RobotConfig/helm_infantry.yaml
cmake --preset Debug
cmake --build --preset Debug
```

成功后可在 `build/Debug/MC02.elf` 找到固件。构建全向轮版本时，将 `-c` 后的文件替换为 `User/RobotConfig/omni_infantry_3.yaml`，重新生成并编译。两种车型使用相同的产物名，可查看生成文件 `User/xrobot_main.hpp` 的首行确认所选配置。

## 验证范围

2026-12-05 的开发记录覆盖两套车型的配置切换以及 Debug、Release 编译链接。舵轮配置沿用了参考车的几何参数和舵角零位，该批记录未覆盖本车的零位标定或失联停止时序实测。排查版本差异时，请同时记录车型 YAML、构建预设和 Git 提交。[车型切换与构建记录](开发日志.md#build-checks) · [开发文档](开发日志.md)

## 步兵发射机构

[全向轮版](User/RobotConfig/omni_infantry_3.yaml#L209)装配 `InfantryLauncher`、两个 M3508 摩擦轮电机和一个 M2006 拨弹电机，订阅现有 `launcher_cmd`、`launcher_ref`。模块使用 [InfantryLauncher@857d188](https://github.com/QDU-Robomaster/InfantryLauncher/tree/857d18828877165286a19099181e34184db591e6)，配置逐字段沿用 [bsp-dev-c 固定版本的步兵模板](https://github.com/QDU-Robomaster/bsp-dev-c/blob/c7a6c1057d72bf945e52e0a19cdd79c659da84de/User/RobotConfig/omni_infantry_3.yaml)。原有 13 个依赖锁记录保持不变；构建和车型切换命令同上。`User/xrobot.yaml` 仍是没有执行器的最小配置。

模板设置为摩擦轮初始目标 5800 rpm、目标弹速 21 m/s、弹速容差 1 m/s、拨弹减速比 36、10 齿、线程栈 1536 B。PID、方向及以下 CAN 配置均保留上游值，尚未按本车标定。

| 发射电机 | 总线 / 反馈 ID | 方向 | 舵轮版中占用该 ID 的底盘电机 |
| --- | --- | --- | --- |
| `motor_trig` / M2006 | CAN2 / `0x201` | 正向 | `motor_steer_3` |
| `motor_fric_front_left` / M3508 | CAN2 / `0x202` | 反向 | `motor_wheel_3` |
| `motor_fric_front_right` / M3508 | CAN2 / `0x203` | 正向 | `motor_steer_0` |

**[单板舵轮版](User/RobotConfig/helm_infantry.yaml)已移除发射机构、三台发射电机和相关遥控事件。** CAN2 的 `0x201～0x203` 及对应的 `0x200` 控制槽位由上表中的底盘电机独占。CMD 和 Referee 保留共用话题，未创建发射任务。两种车型均需实物验证。

全向轮版沿用上游 DR16 发射事件。左拨杆 TOP 放松发射机构，右拨杆 TOP/MID 为 SAFE、BOT 为 READY。右拨杆 BOT 同时使 CMD 进入 AUTO；该模式要求 AI 与遥控命令同时允许开火，而当前工程没有装配 HostData。因此 READY 只表示摩擦轮就绪，不能视为遥控单独开火的完整链路。此轮没有增加 AI 输入或改变上游操纵逻辑。

源码仍保留上游限制：拨弹单发步进角固定为 `2π/10`；裁判订阅没有新增数据过期保护；发射线程没有利用电机 `Update()` 的返回值阻断输出。已有失控事件、热量控制不能替代本车反馈、掉线和机械验证。配置来源、依赖校验和构建结果见[接入记录](开发日志.md#launcher-integration-20261210)。

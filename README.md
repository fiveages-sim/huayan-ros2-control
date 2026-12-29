# HY7 ros2_control

华沿（Huayan）HY7 单臂/双臂机械臂的 ROS 2 Jazzy `ros2_control` 位置控制硬件插件，
插件名为 `huayan_ros2_control/HuayanHardware`。

## 目录

- [概述](#概述)
- [组件](#组件)
- [目录结构](#目录结构)
- [环境要求](#环境要求)
- [厂家 SDK](#厂家-sdk)
- [编译与安装](#编译与安装)
- [使用](#使用)
- [硬件参数](#硬件参数)
- [关节接口与限位](#关节接口与限位)
- [自动使能与关闭](#自动使能与关闭)
- [安全与故障处理](#安全与故障处理)
- [位置限位与规划](#位置限位与规划)
- [周期 IO 与时序](#周期-io-与时序)
- [常见问题](#常见问题)
- [相关文档](#相关文档)
- [许可证](#许可证)

## 概述

`huayan_ros2_control` 将 HY7 控制器接入 `ros2_control` 和 OCS2 机械臂控制链：

- 支持单臂或双臂位置控制，通过 ServoJ 下发关节位置目标。
- 位置模式下自动完成双臂使能和关闭。
- 每个控制周期只同步读取选中臂关节反馈，不查询机器人状态接口。
- 初始化时从控制柜读取关节允许范围，下发前对超出范围的位置目标进行裁切。

插件负责 ROS 生命周期、接口句柄、单位换算、下发位置校验和停止请求。
`HY7CommanderRos2` 负责主 HRIF 连接和命令下发，`HY7FeedbackSession` 提供关节读取封装。驱动不会主动复位机器人、修改速度倍率或手动释放抱闸。

## 组件

| 组件 | 位置 | 职责 |
| --- | --- | --- |
| 硬件适配层 | `include/huayan_ros2_control/huayan_hardware.h`、`src/huayan_hardware.cpp` | ros2_control 生命周期、接口句柄、单位换算、目标裁切、使能/停止处理和周期 IO |
| 命令封装层 | `include/huayan_ros2_control/command.h`、`src/command.cpp` | `HY7CommanderRos2`、`HY7FeedbackSession`，封装厂家 HRIF C 接口 |
| 厂家 SDK 输入 | `external/` | `HR_Pro.h`、各平台动态库/导入库、校验和与放置说明 |
| 插件描述 | `huayan_ros2_control.xml` | 向 pluginlib 导出 `huayan_ros2_control/HuayanHardware` |

## 目录结构

```text
huayan-ros2-control/
├── CMakeLists.txt
├── package.xml
├── huayan_ros2_control.xml
├── README.md
├── external/
│   ├── README.md
│   ├── SHA256SUMS
│   └── hy7_cpp_examples/
│       ├── samples/HR_Pro.h
│       └── lib/
│           ├── Linux/x86_64/libHR_Pro.so
│           └── Windows/x86_64/
│               ├── MSVC/
│               └── MinGW/
├── include/huayan_ros2_control/
│   ├── command.h
│   └── huayan_hardware.h
└── src/
    ├── command.cpp
    └── huayan_hardware.cpp
```

`external/hy7_cpp_examples/` 下是厂家提供的 SDK 输入文件。当前插件实际支持的平台是
Linux x86_64；厂家同版本发布件里的 Windows x86_64 库也按平台归档在 `external` 中，
但本插件当前不使用它们。各平台文件、版本和校验和见 [external/README.md](external/README.md)。

## 环境要求

- ROS 2 Jazzy 与 `ament_cmake`。
- `hardware_interface`、`pluginlib`、`rclcpp`、`rclcpp_lifecycle`。
- Linux x86_64。
- 厂家 HY7 SDK，版本与文件要求见 [external/README.md](external/README.md)。
- `robot-descriptions-huayan/hy7_description` 中的 HY7 机器人描述和控制器配置。

## 厂家 SDK

默认 SDK 根目录为包内的 `external/hy7_cpp_examples`，也可以通过 `HUAYAN_SDK_ROOT` 指定
其他目录。SDK 的放置、平台目录、校验和见 [external/README.md](external/README.md)。
缺少 `samples/HR_Pro.h` 或对应平台的 `libHR_Pro.so` 时，CMake 配置会直接报错。

插件安装后会把 `libHR_Pro.so` 安装到插件库同目录，并通过 `$ORIGIN` 查找。部署请使用正常
安装；开发用的 `--symlink-install` 仍可能引用源码树里的库。

## 编译与安装

先加载 ROS 2 环境，并确认 `external/hy7_cpp_examples` 中已有 SDK 文件：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select huayan_ros2_control --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

使用其他位置的 SDK 根目录（目录内需包含 `samples/HR_Pro.h` 和 `lib/Linux/x86_64/libHR_Pro.so`）编译：

```bash
colcon build --packages-select huayan_ros2_control \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DHUAYAN_SDK_ROOT=/path/to/sdk_root
```

从其他 SDK 路径切换回包内默认目录时，需要加 `--cmake-clean-cache` 重新配置。

## 使用

机器人模型装配、launch 参数、OCS2 示例和现场检查步骤请参考 HY7 描述包 README。
真机双臂启动示例：

```bash
ros2 launch ocs2_arm_controller demo.launch.py \
  robot:=hy7 type:=dual hardware:=real \
  hardware_device_ip:=192.168.0.10
```

单臂启动示例：

```bash
# 左臂；右臂使用 type:=right
ros2 launch ocs2_arm_controller demo.launch.py \
  robot:=hy7 type:=left variant:=single hardware:=real \
  hardware_device_ip:=192.168.0.10
```

`hardware_*` 启动参数会去掉 `hardware_` 前缀后传给硬件插件。HY7 真机 Xacro 会提供
`device_ip` 和由拓扑决定的 `type`。

位置模式启动前必须确认机器人处于安全状态。运行前确认模型、
控制器 IP 和运动限速正确，工作空间无人，并准备好急停开关。停止 launch 后需要确认双臂
静止且已去使能。

## 硬件参数

以下参数从 `ros2_control` 描述文件的 `<hardware>` 块读取：

| 参数 | 必填 | HY7 Xacro 默认 | 说明 |
| --- | --- | --- | --- |
| `device_ip` | 是 | `192.168.0.10` | 控制器 IPv4 地址。必须是明确的单播地址；0 地址、组播地址和广播地址都会被拒绝。端口固定为 `10003`。 |
| `type` | 是 | 由启动拓扑决定 | `dual`、`left` 或 `right`，选择控制的机械臂。`dual` 控制双臂，`left`/`right` 控制对应单臂。 |

插件始终运行位置模式，自动管理双臂使能，并按 URDF 中声明的关节接口导出状态。

### 由 URDF 和 `ros2_control` 提供的参数

| 参数 | 说明 |
| --- | --- |
| `info_.rw_rate` | `ros2_control` 的硬件更新频率，必须为正数，来自控制器配置而非 `<hardware>` 参数。插件用它设置 ServoJ 周期为 `1 / rw_rate`，并用两倍周期作为延迟警告阈值。 |
| 关节数量 | 单臂 7 个，双臂 14 个。 |
| 关节命名 | 单臂 `joint1..7`；双臂 `left_joint1..7`、`right_joint1..7`。 |
| 命令接口 | 每个关节必须恰好声明一个 `position` 命令接口。 |
| 状态接口 | 每个关节必须声明 `position`，可选声明一个 `velocity`；所有关节的状态接口数量必须一致。 |
| 关节位置范围 | 不从 URDF 读取，初始化时通过 SDK 的 `ReadMaxRange_nJ` 从控制柜读取；启动位姿校验使用原始范围，命令裁切使用围绕范围中点收缩 5%（总跨度 95%）后的范围，收缩系数为驱动内常量 `kCommandLimitScale = 0.95`。 |

## 关节接口与限位

插件根据 URDF 声明导出状态接口：

- 关节声明 `position` 和 `velocity` 时，读取会调用 `ReadActJointPos_nJ` 和
  `ReadActJointVel_nJ`，并发布位置和速度状态。
- 关节只声明 `position` 时，只读取并发布位置。
- 位置模式下每个关节必须有 `position` 命令接口。
- 插件不读取 URDF 关节位置/速度限位进行校验；关节允许范围以控制柜通过 SDK 返回的值为准。
  启动位姿校验使用该原始范围；命令裁切使用围绕范围中点收缩 5% 后的范围（驱动内常量
  `kCommandLimitScale = 0.95`）；超出命令范围的目标位置会被裁切到边界。

HY7 真机 Xacro 现在为每个关节统一声明 `position` 命令接口以及 `position`、`velocity`
状态接口；仿真配置还会声明 `effort` 状态接口。

## 自动使能与关闭

使能由驱动自动管理。激活时执行一次 `GrpEnable(0,0)`；无论单臂还是双臂，关闭时由驱动
执行 `GrpDisable(0,0)`。不要配置硬件组件自动重启。

驱动不读取机器人状态，因此无法判断机械臂在启动时是否已经使能；请按现场流程确保启动前
状态明确。

必须保证独占访问。主连接会对 `/tmp/huayan-hy7-session.lock` 加 `flock` 文件锁，使用相同
锁约定的其他进程会被拒绝。

## 安全与故障处理

### 激活流程

- 初始化时检查双臂型号，并通过 `ReadMaxRange_nJ` 读取选中臂关节范围。
- 初始化读取的关节位置必须位于 SDK 返回的关节范围内。
- 激活时直接执行 `GrpEnable(0,0)`，不查询 FSM、使能或急停状态。
- 依次对选中臂执行 `StartServo`，等待 10 ms 后重新读取关节位置，同步命令接口并下发
  首个保持目标。
- 驱动不调用 `ReadRobotState`、`ReadCurFSMFromCPS`、`ReadEmergencyInfo`，因此不会在周期中
  检测急停、安全防护、故障码或其他 FSM 状态。

### 故障与停止

- 每个周期的 `read()` 只读取选中臂关节位置和速度；SDK 调用失败会锁存故障并请求停止。
- `PushServoJ_nJ` 返回非 0 时会锁存故障并请求停止，`write()` 随后返回 ERROR。
- 生命周期清理通过 `GrpStop` 停止已启动的臂，然后调用 `GrpDisable(0,0)`。
- 驱动不再轮询或确认停止/去使能后的状态，只根据 SDK 返回码判断调用是否成功。
- 对于双臂会话，如果左臂停止被接受而右臂停止返回 `40102`，会记录警告。
- 指令被拒绝、通信中断或进程被杀都可能导致双臂仍处于使能状态。驱动无法通过状态接口
  确认机械臂是否真正停止或去使能，必须按现场独立的安全流程检查。

### 操作人员注意

- 保持工作空间无人，并确保急停开关随时可用。
- 使能前核对机器人型号、控制器 IP 和运动限值。
- 不要在未遵守共享锁约定的情况下运行其他控制同一控制柜的程序。
- 停止后确认双臂静止且已去使能。如果去使能未确认，应按机械臂仍可能处于使能状态处理。

## 位置限位与规划

插件不再使用固定的速度、加速度、加加速度常量，也不读取 URDF 限位做校验。初始化时通过
`HRIF_ReadMaxRange_nJ` 从控制柜读取每个关节的允许位置范围；运行中下发的目标位置使用围绕
该范围中点收缩 5% 后的边界（驱动内常量 `kCommandLimitScale = 0.95`），超出时会被裁切到
该边界后再发送。读取并发布的关节状态保持原始值，不做缩放。

HY7 描述包默认控制器 IP 为 `192.168.0.10`，FA 可通过 `hardware_device_ip` 覆盖。规划和控制
的限位与 IP 无关。修改几何或限位后需要使用新的 `OCS2_PLANNING_URDF_DIR`。

运行过程中，即使测得位置超出控制柜范围，驱动仍会发布有限值；但 SDK 错误或采样不完整
仍会停止位置输出。

FA 负责规划轨迹，`ros2_control` 负责执行命令限幅。需要保持 `enforce_command_limits`
开启，并使用 HY7 Xacro。直接调用插件的上层会绕过框架限幅。驱动在下发任一只手臂前检查
输出位置是否有限，并按 SDK 读取的关节范围中点收缩 5% 后的边界裁切；不强制限制单步速度、加速度、加加速度或跟踪误差。
控制柜的跟随误差保护尚未独立验证。无效采样会在发送任一只手之前被拒绝。写入中途发生
传输失败时只能尽力请求停止，不会自动重试轨迹。

HY7 默认配置为：单臂 `controller_manager` 和 OCS2 更新频率 100 Hz，双臂 50 Hz，MPC
频率与之匹配（单臂 100 Hz，双臂 50 Hz）。位置模式下驱动使用有效的 ros2_control 硬件频率
（`info_.rw_rate`），初始化时将 ServoJ 周期设置为 `1 / rw_rate` 秒：按随包 YAML，单臂为
10 ms，双臂为 20 ms。前瞻时间保持 50 ms。修改 YAML 频率后需要重启。

## 周期 IO 与时序

插件只使用一个 BoxID 0 的 HRIF 连接，不创建后台状态监控线程或第二个 BoxID 1 连接。
每个周期由 `read()` 读取选中臂关节反馈，由 `write()` 下发 ServoJ 目标：

| 阶段 | SDK 调用 |
| --- | --- |
| `read()` 选中臂 | `ReadActJointPos_nJ`；声明速度接口时再调用 `ReadActJointVel_nJ` |
| `write()` 选中臂 | `PushServoJ_nJ`，逐臂检查返回值 |

双臂位置控制运行时，`read()` 和 `write()` 都按 50 Hz 调用；单臂配置按 100 Hz 调用。
每次写入都要求先有一次成功的读取。驱动在下发前校验整组命令；左臂命令被拒绝时会抑制
右臂命令。没有目标队列、自动重试或后台位置缓存。controller_manager 的读取和写入耗时
包含对应 SDK 调用，包括 ServoJ 应答。

驱动在采集后和每次周期下发前检查关节采样年龄，上限为两个硬件周期（100 Hz 时为 20 ms）。
最后一个应答返回较晚仍可能导致控制周期超时。写入周期非正时位置控制会进入故障。

只做耗时测试不能证明完整位置控制回路可以投运。带负载的 ServoJ 时序、控制柜看门狗行为和
物理抱闸状态仍未验证。OCS2 任务速度软约束独立于本驱动的检查，不能当作执行器限位使用。

## 常见问题

| 现象 | 处理 |
| --- | --- |
| CMake 报 `HY7 SDK header/library missing` | 按 [external/README.md](external/README.md) 放置 SDK 文件，或通过 `-DHUAYAN_SDK_ROOT` 指定目录。 |
| 找不到插件 `huayan_ros2_control/HuayanHardware` | 重新编译并 source 工作空间，确认 `huayan_ros2_control.xml` 已安装且 pluginlib 能发现该包。 |
| 初始化报 `HY7 session lock unavailable` | 另一个 HY7 进程持有 `/tmp/huayan-hy7-session.lock`，先停止该进程或等待其退出。 |
| 激活时拒绝启动 | 检查型号、SDK 关节范围读取和 `GrpEnable` 返回码；驱动不查询 FSM 或急停状态。 |
| 关节或接口校验失败 | 核对关节命名和接口数量；自定义 URDF 要与 HY7 Xacro 保持一致。 |
| 去使能失败或状态未知 | 不要自动重启。到现场确认双臂状态并执行现场安全流程；驱动不查询状态，无法凭软件确认抱闸已锁住。 |
| 运行中修改频率不生效 | ServoJ 周期在初始化时由 `info_.rw_rate` 固定；修改 YAML 频率并重启。 |
| 反馈位置超出控制柜范围 | 驱动仍会发布有限的实测位置，需要检查模型和控制柜配置。 |

## 相关文档

- HY7 模型、OCS2 配置、launch 示例和真机检查表：
  `src/robot-descriptions-huayan/hy7_description/README.md`。
- 厂家 SDK 的版本、平台目录、校验和与 CMake 覆盖方式：
  [external/README.md](external/README.md)。
- 公共机器人部件和通用 launch 工具：
  `src/robot-descriptions-common/README.md`。

## 许可证

本包为专有许可证，见 `package.xml`。厂家 SDK 文件或安装目录的分发受厂家条款约束，
详见 [external/README.md](external/README.md)。

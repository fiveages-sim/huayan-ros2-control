# HY7 ros2_control

华沿（Huayan）HY7 单臂/双臂机械臂的 ROS 2 Jazzy `ros2_control` 硬件插件，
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
- [关节接口](#关节接口)
- [运行模式](#运行模式)
- [自动使能与关闭](#自动使能与关闭)
- [安全与故障处理](#安全与故障处理)
- [位置限位与规划](#位置限位与规划)
- [周期 IO 与时序](#周期-io-与时序)
- [常见问题](#常见问题)
- [相关文档](#相关文档)
- [许可证](#许可证)

## 概述

`huayan_ros2_control` 将 HY7 控制器接入 `ros2_control` 和 OCS2 机械臂控制链，支持：

- 位置模式：单臂或双臂的 ServoJ 位置控制。
- 反馈模式：只读取关节位置和速度，不使能机械臂，也不发送运动指令。
- 位置模式下自动完成双臂使能和关闭；也支持由外部手动使能。
- 在独立的状态监控连接上监测机械臂状态和通信新鲜度。
- 激活前检查型号、关节范围、运动限位和 URDF 配置。

插件负责 ROS 生命周期、接口句柄、单位换算、下发位置校验和停止请求。
`HY7CommanderRos2` 负责主 HRIF 连接，`HY7FeedbackSession` 在第二个 BoxID 上提供只读
状态查询。驱动不会主动复位机器人、修改速度倍率或手动释放抱闸。

## 组件

| 组件 | 位置 | 职责 |
| --- | --- | --- |
| 硬件适配层 | `include/huayan_ros2_control/huayan_hardware.h`、`src/huayan_hardware.cpp` | ros2_control 生命周期、接口句柄、单位换算、目标校验、停止处理和受保护 IO 协调 |
| 异步状态监控 | `src/async_io.cpp` | 后台 BoxID 1 状态扫描、新鲜度检查、监控线程启停和故障锁存 |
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
    ├── async_io.cpp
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

使用解压后的厂家 SDK 目录（该目录下是扁平 `lib/` 布局）编译：

```bash
colcon build --packages-select huayan_ros2_control \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DHUAYAN_SDK_ROOT=/path/to/extracted/hy7_cpp_examples
```

从其他 SDK 路径切换回包内默认目录时，需要加 `--cmake-clean-cache` 重新配置。

## 使用

机器人模型装配、launch 参数、OCS2 示例和现场检查步骤请参考 HY7 描述包 README。
真机双臂启动示例：

```bash
ros2 launch ocs2_arm_controller demo.launch.py \
  robot:=hy7 type:=dual hardware:=real \
  hardware_host:=192.168.0.10 hardware_mode:=position
```

单臂启动示例：

```bash
# 左臂；右臂使用 type:=right
ros2 launch ocs2_arm_controller demo.launch.py \
  robot:=hy7 type:=left variant:=single hardware:=real \
  hardware_host:=192.168.0.10 hardware_mode:=position
```

`hardware_*` 启动参数会去掉 `hardware_` 前缀后传给硬件插件。HY7 真机 Xacro 会提供
`host`、`side`、`mode`、`async_io`、`guard_rate`、`auto_enable`、`max_velocity`、
`max_acceleration` 和 `max_jerk`。

位置模式启动前必须确认机器人处于安全状态，预检期间双臂必须静止。运行前确认模型、
控制器 IP 和运动限速正确，工作空间无人，并准备好急停开关。停止 launch 后需要确认双臂
静止且已去使能。

## 硬件参数

以下参数从 `ros2_control` 描述文件的 `<hardware>` 块读取。最后一列是 HY7 真机 Xacro
提供的默认值；自定义 URDF 必须显式提供必填参数。

| 参数 | 作用范围 | 必填 | HY7 Xacro 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `host` | 全部模式 | 是 | `192.168.0.10` | 控制器 IPv4 地址。必须是明确的单播地址；0 地址、组播地址和广播地址都会被拒绝。 |
| `side` | 全部模式 | 是 | 由臂拓扑决定 | `dual`、`left` 或 `right`，选择控制的机械臂。 |
| `mode` | 全部模式 | 是 | `position` | `position` 或 `feedback`。 |
| `async_io` | 全部模式 | 否 | `true` | `true` 使用 BoxID 1 后台状态监控；`false` 在单连接中同步查询全部状态，仅用于诊断。 |
| `guard_rate` | 受保护模式 | 否 | `50` | 状态监控频率（Hz），必须是正整数。 |
| `auto_enable` | 位置模式 | 是 | `true` | 是否由驱动执行 `GrpEnable`/`GrpDisable` 并管理双臂。必须是 `true` 或 `false`。 |
| `max_velocity` | 位置模式 | 是 | `${pi}` rad/s | 速度上限，必须为正数，并同时不超过 URDF 和控制器限值。 |
| `max_acceleration` | 位置模式 | 是 | `1.0` rad/s² | 加速度上限，必须为正数，并检查控制器限值。 |
| `max_jerk` | 位置模式 | 是 | `5.0` rad/s³ | 加加速度上限，必须为正数，并检查控制器限值。 |

## 关节接口

- 单臂配置使用 `joint1` 到 `joint7`；双臂配置使用 `left_joint1` 到 `left_joint7`，
  以及 `right_joint1` 到 `right_joint7`。
- 位置模式要求每个关节声明一个 `position` 命令接口。
- 状态接口为 `position`；除非双臂 Xacro 的 `position_only_feedback` 选项关闭速度反馈，
  否则同时包含 `velocity`。
- 位置模式要求 URDF 提供有限的位置限位和正的关节速度上限，且配置的 `max_velocity`
  不能超过 URDF 的速度上限。
- 反馈模式不声明命令接口，也不会向控制器发送目标值。

## 运行模式

| 模式 | 使能机械臂 | 启动 ServoJ | 发送目标 | 用途 |
| --- | --- | --- | --- | --- |
| `position` | `auto_enable=true` 时使能 | 是 | 是 | OCS2/ros2_control 位置控制 |
| `feedback` | 否 | 否 | 否 | 只读关节反馈和诊断 |

位置模式激活时会执行状态预检、按需使能双臂、检查限位、在选中的臂上启动 ServoJ、
等待 Moving(25)，并将命令接口和首个目标同步为刚测得的关节角。详见
[安全与故障处理](#安全与故障处理)。

## 自动使能与关闭

HY7 真机 Xacro 默认传入 `auto_enable=true`。激活时如果双臂处于 FSM 24 则执行一次
`GrpEnable`；如果双臂已经在 FSM 33 且就绪，则跳过使能。只要驱动接管了使能，关闭时就由
驱动负责去使能，单臂模式也是如此。

只有在外部手动管理使能时才使用 `hardware_auto_enable:=false`。此时操作人员需要单独
使能和关闭控制柜；ServoJ 仍然可以在已经使能的机器人上启动。反馈模式永远不会使能或发送
指令。自定义位置 URDF 必须提供 `auto_enable` 为 `true` 或 `false`，缺失或非法值会在
建立 SDK 连接前拒绝初始化。

必须保证独占访问。主连接会对 `/tmp/huayan-hy7-session.lock` 加 `flock` 文件锁，使用相同
锁约定的其他进程会被拒绝。每个实例只允许发起一次使能请求，不要配置硬件组件自动重启。

## 安全与故障处理

### 预检与激活

- 初始化时每个连接检查一次机械臂型号；驱动接管使能时双臂都要检查。
- 使能前，双臂必须在连续三次 50 ms 采样中满足：安全、已连接、静止、状态一致，并且
  要么处于去使能状态（FSM 24，`enabled=0`，`brake=0`），要么处于已使能就绪状态（FSM 33）。
  选中的关节必须位于关节范围内。
- 使能后，双臂还需要连续三次采样同时处于静止、就绪的 FSM 33。已知故障会直接中止；
  其他中间状态只能在超时时间内等待目标状态。使能请求不会重发。
- 启动 ServoJ 前会再次检查待机状态和选中关节范围。`StartServo` 之后等待选中臂上报
  Moving(25)，重新读取当前关节角，并用该采样同步命令接口和首个目标点。位置控制只接受
  选中臂处于 Moving(25)；待机状态下运动标志置位会被拒绝启动。首个目标点必须在范围内。
- 如果重新读取和首次下发超过一个控制周期，驱动会打印警告。仅有反馈时间偏大不会拒绝
  首个目标点。

### 故障与停止

- 发生故障会锁存输出禁止并请求停止。停止请求先于等待监控线程退出发出；如果 SDK 调用
  正在阻塞，停止动作可能被延迟。
- 生命周期清理会等待双臂回到静止待机再请求去使能。每个状态转换要求连续三次有效轮询，
  且双臂对期望状态一致、安全、静止后才算完成。
- 对于驱动接管的双臂会话，如果左臂停止被接受而右臂停止返回 `40102`，只有在双臂都上报
  安全、静止、已去使能后才作为警告记录；仅凭这一次拒绝不能证明机械臂已停止。
- 监控线程故障后，下一次 read/write 返回 ERROR。清理流程会保留成对的停止结果等待验证，
  不会单独重发右臂停止；如果验证失败，后续清理保持失败状态，也不会重新发送该停止请求。
  其他停止错误和未确认的清理结果都按失败处理。
- 每个状态转换以 50 ms 间隔轮询，超时 5 s（不包含 SDK 内部可能的阻塞时间）。清理过程
  可能会拖慢正在结束的控制器周期。
- 指令被拒绝、通信中断或进程被杀都可能导致双臂仍处于使能状态。如果去使能未确认，必须
  按现场独立的安全流程处理。不能仅凭状态码推断物理抱闸已经锁住。被拒绝或未确认的去使能
  不会自动重试。

### 操作人员注意

- 保持工作空间无人，并确保急停开关随时可用。
- 使能前核对机器人型号、控制器 IP 和运动限值。
- 不要在未遵守共享锁约定的情况下运行其他控制同一控制柜的程序。
- 停止后确认双臂静止且已去使能。如果去使能未确认，应按机械臂仍可能处于使能状态处理。

## 位置限位与规划

HY7 描述包默认控制器 IP 为 `192.168.0.10`，FA 可通过 `hardware_host` 覆盖。规划和控制
的限位与 IP 无关。修改几何或限位后需要使用新的 `OCS2_PLANNING_URDF_DIR`。

位置模式还要求 `max_velocity`（rad/s）、`max_acceleration`（rad/s²）和 `max_jerk`
（rad/s³）为正数。初始化时会校验 URDF 的位置限位，并检查请求速度是否超过 URDF 速度
上限。使能或启动 ServoJ 前，会逐个关节比较范围、运动限位与通过 SDK 从控制柜读取的值；
查询失败、读数非法或限位超过控制柜设置都会拒绝激活。

运行过程中，即使测得位置超出 URDF 范围，驱动仍会发布有限值；但 SDK 错误、采样不完整、
状态不安全或失去就绪状态仍会停止位置输出。受保护模式下驱动分别检查关节采样和状态采样
的年龄。SDK 调用可能阻塞。

FA 负责规划轨迹，`ros2_control` 负责执行命令限幅。需要保持 `enforce_command_limits`
开启，并使用 HY7 Xacro，使 URDF 速度上限与控制器比较的速度上限一致。直接调用插件的上层
会绕过框架限幅。驱动在下发任一只手臂前检查输出位置是否有限、是否在绝对范围内，但不强制
限制单步速度、加速度、加加速度或跟踪误差。控制柜的跟随误差保护尚未独立验证。无效采样会
在发送任一只手臂前被拒绝。写入中途发生传输失败时只能尽力请求停止，不会自动重试轨迹。

HY7 默认配置为：单臂 `controller_manager` 和 OCS2 更新频率 100 Hz，双臂 50 Hz，MPC
频率与之匹配（单臂 100 Hz，双臂 50 Hz）。位置模式下驱动使用有效的 ros2_control 硬件频率
（`info_.rw_rate`），初始化时将 ServoJ 周期设置为 `1 / rw_rate` 秒：按随包 YAML，单臂为
10 ms，双臂为 20 ms。前瞻时间保持 50 ms。修改 YAML 频率后需要重启。

## 周期 IO 与时序

默认 `async_io=true` 只把状态监控放到后台。单臂和双臂配置都使用 10003 端口上的两个会话。
配置阶段会检查被监控的型号，并在使能前对 BoxID 1 做一次状态查询。驱动接管使能时，
非选中臂也会被监控。生命周期检查、首个保持采样和清理过程保持同步执行。

双臂位置控制运行时的默认调度如下：

| 线程 | BoxID | 频率 | SDK 调用顺序 |
| --- | --- | --- | --- |
| ros2_control 读取 | 0 | 50 Hz | 先左臂后右臂调用 `ReadActJointPos_nJ` |
| ros2_control 写入 | 0 | 50 Hz | 先左臂后右臂调用 `PushServoJ_nJ`，逐个检查返回值 |
| 状态监控 | 1 | 50 Hz | 对每个被监控臂依次调用 `ReadRobotState`、`ReadCurFSMFromCPS`、`ReadEmergencyInfo` |

单臂会话只对选中的臂做关节 IO；驱动接管使能时，状态监控仍会检查双臂。如果导出了速度
接口，读取时还会在每个臂的位置查询之后调用 `ReadActJointVel_nJ`。反馈模式不发送目标。
SDK 读取成功并不代表控制柜内部传感器刷新率已得到确认。

- 读取会向状态接口发布完整采样，每次写入都要求先有一次新的读取。驱动在下发前校验整组
  命令；左臂命令被拒绝时会抑制右臂命令。没有目标队列、自动重试或后台位置缓存。
  controller_manager 的读取和写入耗时包含对应 SDK 调用，包括 ServoJ 应答。
- 驱动在采集后和每次周期下发前检查关节采样年龄。上限为从读取开始算起的两个硬件周期
  （100 Hz 时为 20 ms）。最后一个应答返回较晚仍可能导致控制周期超时。
- 监控线程以每次扫描的第一个查询时间戳作为新鲜度基准。位置模式下，选中臂必须保持
  Moving(25) 且就绪；非选中臂必须就绪且处于 FSM 33 或 25。失去就绪状态、急停或出现
  非预期 FSM 时会禁止输出并请求停止。控制器在读取期间和每次下发前也会检查监控新鲜度。
  截止时间为两个监控周期（默认 `hardware_guard_rate:=50` 时为 40 ms）。降低监控频率会
  延长故障检测时间和允许的状态年龄。SDK 阻塞会延迟停止或清理。该软件监控不能替代独立的
  急停回路。
- 写入周期非正时，位置控制会进入故障。

用于诊断时可设置 `hardware_async_io:=false`：所有查询在同一个连接中同步执行，没有独立
监控线程及其新鲜度检查。随包的 HY7 OCS2 配置使用 `cached_ob_state: false`，以保留观测中
的实测关节位置。

只做耗时测试不能证明完整位置控制回路可以投运。带负载的 ServoJ 时序、控制柜看门狗行为和
物理抱闸状态仍未验证。OCS2 任务速度软约束独立于本驱动的检查，不能当作执行器限位使用。

## 常见问题

| 现象 | 处理 |
| --- | --- |
| CMake 报 `HY7 SDK header/library missing` | 按 [external/README.md](external/README.md) 放置 SDK 文件，或通过 `-DHUAYAN_SDK_ROOT` 指定目录。 |
| 找不到插件 `huayan_ros2_control/HuayanHardware` | 重新编译并 source 工作空间，确认 `huayan_ros2_control.xml` 已安装且 pluginlib 能发现该包。 |
| 初始化报 `HY7 session lock unavailable` | 另一个 HY7 进程持有 `/tmp/huayan-hy7-session.lock`，先停止该进程或等待其退出。 |
| 激活时拒绝启动 | 双臂必须在连续采样中安全、已连接、静止且处于相同的 FSM 24 或 33。检查示教器和启动日志。 |
| 关节或接口校验失败 | 核对关节命名、接口数量、URDF 位置限位以及 `max_velocity`；自定义 URDF 要与 HY7 Xacro 保持一致。 |
| 去使能未确认 | 不要自动重启。到现场确认双臂状态并执行现场安全流程；仅凭软件状态不能证明抱闸已锁住。 |
| 运行中修改频率不生效 | ServoJ 周期在初始化时由 `info_.rw_rate` 固定；修改 YAML 频率并重启。 |
| 反馈位置超出 URDF 范围 | 驱动仍会发布有限的实测位置，需要检查模型和控制柜配置。 |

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

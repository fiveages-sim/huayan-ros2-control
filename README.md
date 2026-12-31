# huayan_ros2_control

华沿（Huayan）HY7 单臂/双臂机械臂的 ROS 2 Jazzy `ros2_control` 位置控制硬件插件，插件名为
`huayan_ros2_control/HuayanHardware`。

本包负责把 HY7 控制柜接入 `ros2_control` 和 OCS2 控制器链。10003 端口用于连接、状态机、
使能和启动配置；每个控制周期通过 8892 高速下发 ServoJ 位置目标，并通过 8893/8894 高速读取
左右臂状态。插件支持单臂或双臂关节位置控制、`dual`/`left`/`right` 三种拓扑，自动管理
共享使能和关闭，并在初始化时从控制柜读取关节范围、按范围裁切下发目标。

插件不提供力矩/速度控制模式、夹爪、力传感器、抱闸释放或速度倍率修改。启动时会在
`on_configure` 阶段检查控制器状态机，并按需尝试复位、重新上电和初始化控制器。单臂模式
仍由控制柜统一使能双臂，详见[自动使能与关闭](#4-自动使能与关闭)。

## 目录

- [一、面向使用者](#一面向使用者)
  - [1. 编译安装](#1-编译安装)
  - [2. 启动机器人](#2-启动机器人)
  - [3. 位置控制与关节限位](#3-位置控制与关节限位)
  - [4. 自动使能与关闭](#4-自动使能与关闭)
  - [5. 常用启动参数](#5-常用启动参数)
  - [6. 安全提醒](#6-安全提醒)
  - [7. 常见问题](#7-常见问题)
- [二、面向开发者](#二面向开发者)
  - [8. 程序架构](#8-程序架构)
  - [9. 重要设计说明](#9-重要设计说明)
  - [10. 全部参数说明](#10-全部参数说明)
  - [11. 编译与自检](#11-编译与自检)
- [三、开发注意事项与限制](#三开发注意事项与限制)
  - [12. 开发注意事项](#12-开发注意事项)
  - [13. 目前限制](#13-目前限制)

---

## 一、面向使用者

### 1. 编译安装

先加载 ROS 2 环境，再编译本包：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select huayan_ros2_control --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

包内的 `external/hy7_cpp_examples` 已经带有插件使用的厂家 SDK（V1.0.18.0）：头文件
`samples/HR_Pro.h` 和 Linux x86_64 运行库 `lib/Linux/x86_64/libHR_Pro.so`。当前插件只支持
Linux x86_64；厂家发布件中同版本的 Windows 库仅作为归档保留，插件不会加载。

SDK 文件、校验和与放置方法见 [external/README.md](external/README.md)。需要指定工作空间外的
SDK 根目录时：

```bash
colcon build --packages-select huayan_ros2_control \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DHUAYAN_SDK_ROOT=/path/to/sdk_root
```

SDK 根目录内需要包含 `samples/HR_Pro.h` 和 `lib/Linux/x86_64/libHR_Pro.so`。从其他 SDK 路径
切回默认目录时，需要加 `--cmake-clean-cache` 重新配置。

正常安装会把 `libHR_Pro.so` 安装到插件库同目录，并通过 `$ORIGIN` 查找；开发使用的
`--symlink-install` 仍可能引用源码树中的库。

### 2. 启动机器人

启动前请确认：控制柜已上电、电脑能访问控制器 IP、机械臂周围没有障碍物、急停开关在手边，
并且急停已经释放、安全光幕和安全 IO 已经恢复。插件在启动准备阶段会读取控制器 FSM：

- 若控制器处于可复位的报警状态，并且急停/安全光幕信号已经恢复，会尝试一次复位；
- 若本体供电已切断或控制器未初始化，会按状态机顺序自动重新上电和初始化；
- 若急停/安全光幕仍有有效信号，或控制器处于示教、自由驱动、程序运行、机器人运动等状态，
  启动会直接失败并打印当前 FSM，需要现场处理后再启动。

自动上电、初始化和复位只有在急停/安全光幕信号都已恢复时才会执行，并且最多等待 60 s。
启动前必须确认工作空间安全，因为这些操作会真实改变控制器的供电和机器人状态。

不接真机时，可以用 `mock_components` 先检查控制器和界面：

```bash
ros2 launch ocs2_arm_controller demo.launch.py robot:=hy7 hardware:=mock_components
```

单臂仿真（右臂把 `type:=left` 换成 `type:=right`）：

```bash
ros2 launch ocs2_arm_controller demo.launch.py robot:=hy7 type:=left variant:=single \
  hardware:=mock_components
```

连接真机时，用 `hardware:=real` 并指定控制器地址。双臂启动示例：

```bash
ros2 launch ocs2_arm_controller demo.launch.py robot:=hy7 type:=dual hardware:=real \
  hardware_device_ip:=192.168.0.10
```

单臂启动示例（左臂；右臂使用 `type:=right`）：

```bash
ros2 launch ocs2_arm_controller demo.launch.py robot:=hy7 type:=left variant:=single \
  hardware:=real hardware_device_ip:=192.168.0.10
```

`hardware_*` 开头的参数由公共启动工具去掉前缀后传给 Xacro。HY7 真机 Xacro 为其提供
`device_ip` 和由拓扑决定的 `type` 参数，插件再从 `<hardware>` 块读取这两个参数。
`type` 同时决定机器人描述和插件控制的机械臂：`dual` 控制双臂，`left`/`right` 只控制对应
单臂。单臂真机必须同时使用 `type:=left/right` 和 `variant:=single`；双臂使用默认的
`variant`。硬件组件名称为 `HY7_System`。

需要停止控制时，可以在终端按 `Ctrl+C`，或者让硬件组件进入非活动状态：

```bash
ros2 control set_hardware_component_state HY7_System inactive
```

> 注意：HY7 的使能是控制柜级别的，双臂共享同一个状态机。即使以单臂模式启动，驱动也会执行
> `GrpEnable(0,0)` 使能控制器，并在关闭时对双臂共享的状态机执行去使能；只有选中的手臂会
> 启动 ServoJ。停止控制前请确认两臂的运动范围都已清空，停止后到现场确认两臂静止且已去使能。

### 3. 位置控制与关节限位

插件固定使用位置模式：每个关节只有一个 `position` 命令接口，不读取或切换控制模式。关节
命名和状态接口由 URDF/<ros2_control> 决定：

| 拓扑 | 关节名 | 读取/发布的反馈 |
| --- | --- | --- |
| `dual` | `left_joint1..7`、`right_joint1..7` | 位置；声明速度接口时同时读取速度 |
| `left` / `right` | `joint1..7` | 位置；声明速度接口时同时读取速度 |

- 每个关节必须恰好声明一个 `position` 命令接口；状态接口必须是 `position`，或
  `position` + `velocity` 两个接口，所有关节的状态接口数量必须一致。
- 真机 Xacro 为每个关节声明 `position` 命令接口和 `position`、`velocity` 状态接口。
  仿真 Xacro 还会声明 `effort` 状态接口，但该接口由仿真硬件使用，真机插件不接受三个状态
  接口。
- 插件不读取 URDF 中的关节位置/速度限位。初始化时通过 `HRIF_ReadMaxRange_nJ` 从控制柜读取
  每个关节的允许范围（SDK 返回度，插件换算为弧度）。
- 激活时的初始位姿必须位于控制柜返回的原始范围内，否则拒绝激活。
- 运行中下发目标时，每个关节的指令上下限在控制柜返回范围的两端各向内收缩 3°
  （常量 `kCommandLimitMargin = 3°`）；超出的目标会被裁切到边界。读取并发布的实测位置
  保持原始值，不在反馈中裁切。
- 随包 YAML 中 `controller_manager` 和 `ocs2_arm_controller` 的 `update_rate` 都是 250 Hz；
  MPC 频率在双臂和单臂配置中均为 100 Hz。高速读写随 `controller_manager` 的
  `read`/`write` 周期执行；8892 的 ServoJ 启动参数固定为增益 4000、前瞻 0.05 s、模式 1。
  修改 YAML 频率后需要重启硬件组件。

### 4. 自动使能与关闭

使能由控制柜统一管理，状态机由双臂共享。控制器的复位、上电和初始化在 `on_configure`
阶段完成，使能和 ServoJ 在 `on_activate` 阶段完成。

启动准备（`on_configure`）：

1. 连接 HRIF（固定端口 10003），读取当前 FSM。
2. 若控制器处于可复位错误状态，先读取急停/安全光幕信号；信号都已恢复时调用
   `GrpReset(0,0)` 尝试一次复位，并在 10 s 内等待离开错误状态。
3. 若 FSM 为 `BoxDisconnected(2)`、`Blackout(7)` 或 `ControllerDisconnected(14)`，分别调用
   `Connect2Box`、`Electrify`、`Connect2Controller`；每一步都轮询 FSM，整体最多等待 60 s。
4. 进入 `Disabled(24)` 或 `Standby(33)` 后，校验左右型号、读取关节范围和初始反馈。
5. 如果急停/安全光幕仍有有效信号、复位后仍报错、控制器处于示教/自由驱动/程序运行/
   机器人运动等状态，或 60 s 内没有就绪，启动失败并打印当前 FSM。

激活时执行以下流程：

1. 检查启动位姿和当前状态；
2. 如果 FSM 为 `Disabled(24)`，执行 `GrpEnable(0,0)`，控制器进入
   `Disabled(24) → Standby(33)` 的变迁；如果已经是 `Standby(33)`，直接复用，不重复使能；
3. 每 20 ms 通过 `ReadCurFSMFromCPS` 读取状态机，最多等待 30 s，直到进入 `Standby(33)`；
4. 打开高速链路：每只选中手臂一条 8892 连接，以及对应的 8893/8894 状态流；等待两帧有效
   状态反馈；
5. 对每只选中手臂通过 8892 发送 `StartServo` 和当前位置保持命令，并持续发送保持命令，
   直到该臂确认进入 ServoJ FSM 25（最多 2 s）；
6. 重新从状态流读取位置，同步全部 `position` 命令接口并再下发一次保持命令，然后开始周期
   读写。

`GrpEnable` 的返回码只表示命令是否被接受，不代表已经进入 `Standby(33)`。如果等待超时或
读取 FSM 失败，驱动拒绝激活并记录当前 FSM；此时控制器仍可能处于过渡、报警或急停状态，需要
按现场流程处理。

关闭时，驱动先通过 8892 给已启动手臂发送 `StopServo`，等待 20 ms 后关闭高速链路，再对已
启动手臂执行 `GrpStop`，等待共享状态机回到 `Standby(33)`，然后执行 `GrpDisable(0,0)` 并
等待进入 `Disabled(24)`。每个状态等待最多 30 s。双臂关闭时，如果左臂
`GrpStop` 已被接受而右臂随后返回 `40102`，这是共享状态机已经进入 `Stopping(27)` 的正常
表现：驱动不再把这次拒绝当作额外故障，而是等待状态回到 `Standby(33)` 后继续去使能。只有
等待超时、`GrpDisable` 被拒绝或读取 FSM 失败时才会记录错误。

自动复位只在启动准备阶段尝试一次，且只在急停/安全光幕信号已恢复时执行；运行中发生的
错误不会自动复位。驱动不修改速度倍率、不手动释放抱闸，也不会自动重启硬件组件。控制器
状态机是控制器级别的全局状态，碰撞、急停、安全防护或维护异常需要现场解除原因并复位后
再重新启动。

驱动不提供进程互斥或文件锁。现场必须保证同一控制柜只有一个 ROS 控制进程；误启动第二个
驱动会同时访问控制柜。

### 5. 常用启动参数

以下参数直接加在 `ros2 launch ...` 命令后面即可，其他参数见[全部参数说明](#10-全部参数说明)。

| 启动参数 | 默认值 | 作用 |
| --- | --- | --- |
| `robot:=hy7` | 演示入口默认 `cr5`，启动 HY7 必须显式指定 | 选择 HY7 机器人描述 |
| `type:=dual` | `dual`（HY7 Xacro 默认） | 拓扑：`dual`、`left`、`right` |
| `variant:=single` | 空 | 单臂模式必须同时指定；双臂保持默认 |
| `hardware:=real` | `mock_components` | 使用真机插件；`mock_components` 用于无硬件检查 |
| `hardware_device_ip:=192.168.0.10` | `192.168.0.10` | 控制器 IPv4 地址，仅真机有效 |
| `hardware:=isaac` | `mock_components` | 使用 Isaac Sim 后端，当前插件不参与 |

`hardware:=real` 会加载 `huayan_ros2_control/HuayanHardware`。HY7 真机需要同时提供
`device_ip` 和 `type`；两者由 HY7 Xacro 写入 `<hardware>` 块。当前 HY7 描述包不支持夹爪、
外部力传感器或 TCP 偏置参数，`left_type`、`right_type`、`ft`、`left_ft`、`right_ft`
需要保持 `none`，`tcp_offset_*` 需要保持为空。

### 6. 安全提醒

- 本插件不会自动触发急停，但启动准备阶段会在急停/安全光幕信号已恢复的前提下自动执行复位、
  重新上电和控制器初始化；不会释放抱闸或修改速度倍率。自动动作会真实改变控制器的供电和
  机器人状态，启动前必须确认工作空间安全，并把手放在急停开关附近。
- HY7 的使能和状态机由双臂共享；即使单臂模式，另一只手臂也处于控制器的使能管理范围内。
  操作前必须确认两臂的安全空间，不能只检查被控制的那只手臂。
- 驱动在周期中不检测急停、安全光幕、安全 IO、碰撞或故障码；这些状态只能通过控制柜自身
  安全回路处理。8892 是无应答通道，命令是否被状态机接受不能由发送返回判断；8893/8894
  状态流不包含急停、故障码或完整 FSM。状态流超时/断开或 8892 发送失败等软件可见故障会
  锁存故障并请求停止，但不应把软件停止当作安全功能。
- 停止或关闭控制时不要立即重启硬件组件。若日志提示去使能未完成，应把机械臂按仍处于使能
  状态处理，先支撑或隔离机械臂，再按现场安全流程检查状态并在上位机或示教器上处理。
- 随包 OCS2 配置关闭了 `check_collision_before_command`，在线自碰撞检查未启用；运行前
  必须核对模型、控制器 IP、关节范围、运动限速和轨迹。
- 不要同时运行其他控制同一控制柜的程序；插件不提供互斥保护，多个控制程序同时运行会
  造成指令竞争。
- ServoJ 的带负载时序、控制柜看门狗行为和物理抱闸状态尚未完成独立验证；不要把本插件的
  限幅或停止流程当作机械安全限位。

### 7. 常见问题

#### 7.1 激活时报 `StartServo FSM timeout` 或状态流未就绪

8892 的 `StartServo` 没有应答，插件发送启动和保持命令后通过 10003 读取每只手臂的 FSM，
确认是否进入 ServoJ FSM 25；同时要求 8893/8894 状态流在 3 s 内收到有效数据。失败时日志
会给出 FSM 或端口错误信息。请检查：

- 是否有急停、安全防护、安全 IO、碰撞或其它报警；
- 控制器是否仍在 `Enabling(23)`、`Stopping(27)` 等过渡状态；
- 双臂是否共享同一个状态机，另一只手臂是否已经处于不允许运动的状态；
- 8892、8893、8894 是否被其他程序占用，网络和控制器端口是否可达。

插件会在激活时等待 `Standby(33)`；若仍看到失败，说明状态在启动前或等待期间发生了
变化，需要先解除原因，再按现场流程复位后重新启动。不要反复下发运动命令。

#### 7.2 激活一直等待，最后出现 `GrpEnable did not reach Standby(33)`

驱动每 20 ms 读取一次 FSM，最多等待 30 s。超时日志会给出当前 FSM 值。常见 FSM：

| FSM | 含义 |
| --- | --- |
| 5 | 急停处理/急停 |
| 10 | 安全 IO 错误 |
| 12 | 安全防护 |
| 17 | EtherCAT 错误 |
| 22 | 机器人错误 |
| 7 | 本体供电已切断，需要重新上电 |
| 14 | 控制器未初始化，需要初始化控制器 |
| 24 | 去使能 |
| 27 | 停止中 |
| 33 | 待机，可运动 |

先根据 FSM 和上位机 http://192.168.0.10/dist/ 或示教器上的报警信息解除原因，再执行复位。
启动准备阶段会在急停/安全光幕信号恢复后尝试一次复位；复位失败、复位后再次报错或仍处于
不允许的状态时，驱动不会重复复位，也不会用 `GrpEnable` 绕过报警。

#### 7.3 退出时报 `disable failed` 或 `FSM=27`

去使能只能在 `Standby(33)` 下进行，而停止过程会先进入 `Stopping(27)`。当前驱动会等待
状态回到 `Standby(33)` 再执行 `GrpDisable(0,0)`，并等待进入 `Disabled(24)`。如果日志
仍显示失败，按日志中的 FSM 检查：

- 是否被急停、安全 IO 或报警阻塞，导致无法回到 Standby；
- 是否等待超时（去使能和等待都最多 30 s）；
- 是否在停止期间又收到了其他控制命令。

此时把机械臂按仍可能处于使能状态处理，到现场确认两臂状态后再处理。不要在未确认的状态下
直接重启硬件组件。

#### 7.4 日志里出现 `arm=1 GrpStop rc=40102`

双臂关闭时，左臂停止被接受后控制器状态机已经进入停止流程，右臂的 `GrpStop` 可能返回
`40102`（当前状态禁止执行此命令）。这是共享状态机的竞争结果，不是独立故障；驱动会等待
状态回到 `Standby(33)` 后去使能。只有单独的非预期 `GrpStop` 失败才会产生告警。

#### 7.5 CMake 报 SDK 缺失，或启动时找不到插件

- `HY7 SDK header/library missing`：按 [external/README.md](external/README.md) 放置 SDK，
  或使用 `-DHUAYAN_SDK_ROOT` 指定目录。
- 找不到 `huayan_ros2_control/HuayanHardware`：重新编译并 source 工作空间，确认
  `huayan_ros2_control.xml` 已安装且 pluginlib 能发现该包。

#### 7.6 Xacro 报拓扑或 variant 错误

HY7 Xacro 要求 `type` 为 `dual`、`left`、`right` 或 `none`，`variant` 只能为空或
`single`。单臂控制必须使用 `type:=left/right variant:=single`；双臂保持默认 `variant`。
另外，HY7 当前不提供夹爪、外部力和自定义 TCP 模型，对应的 `left_type`、`right_type`、
`ft` 和 `tcp_offset_*` 参数不能设置。

#### 7.7 运行中修改频率不生效，或反馈位置超出范围

高速读写的节奏由 `controller_manager.update_rate` 决定，修改 YAML 频率后需要重启硬件组件。
反馈位置超出控制柜范围时驱动仍会发布有限的实测值，不会裁切反馈；需要检查模型、单位、控制柜
配置和初始位姿。

---

## 二、面向开发者

### 8. 程序架构

控制栈的数据流如下：

```mermaid
flowchart LR
  CMD["ocs2_arm_controller update()<br/>写 position command"] --> W["write()"]
  W -->|"PushServoJ / 8892"| CPS["HY7 控制柜"]
  CPS -->|"8893 / 8894 状态流"| STREAM["状态读取线程"]
  STREAM --> R["read()"]
  R --> CTRL["控制器 / joint_state_broadcaster"]
  FSM["10003 生命周期与设置<br/>GrpEnable / GrpStop / GrpDisable / FSM"] --> CPS
```

主要文件：

```text
include/huayan_ros2_control/
  constants.hpp                 # 端口、状态帧布局、ServoJ 启动参数等常量
  huayan_hardware.h             # ros2_control 适配层：生命周期 override 和 commander_ 成员
  command.h                     # HY7CommanderRos2（状态、helper、SDK 封装）与 Fsm 定义
src/
  huayan_hardware.cpp           # on_* 生命周期和 read/write 实现
  command.cpp                   # HY7CommanderRos2 实现、helper 函数和 FSM 状态分类
external/hy7_cpp_examples/
  samples/HR_Pro.h              # 厂家 SDK 头文件
  lib/Linux/x86_64/libHR_Pro.so # 厂家 Linux x86_64 运行库
  lib/Windows/x86_64/           # 厂家 Windows 库，当前插件不使用
external/README.md              # SDK 版本、放置、校验和与平台说明
huayan_ros2_control.xml         # pluginlib 插件描述
CMakeLists.txt
```

职责划分：

- `HuayanHardware` 继承 `hardware_interface::SystemInterface`，在 `on_init` 解析 `<hardware>`
  参数和关节接口，在 `on_configure`/`on_activate` 编排启动准备、使能和 ServoJ，在
  `read()`/`write()` 处理周期 IO。
- `HY7CommanderRos2` 持有全部机器人状态，封装唯一的 BoxID 0 HRIF 连接（10003）、型号/范围/
  反馈读取、使能/去使能、FSM 轮询、8892 原始 `StartServo`/`PushServoJ`/`StopServo`、8893/8894
  状态流读取和 10003 `GrpStop`。
- 停止、启动复位/上电/初始化、命令裁切、快照、`push` 等 helper 都是 `HY7CommanderRos2`
  的成员，实现在 `command.cpp`；`Fsm` 定义在 `command.h`，状态分类在 `command.cpp`。
  `HuayanHardware` 作为友元访问这些 helper 和状态，自身只保留生命周期逻辑。
- 时间关键路径不再调用 10003 SDK：`write()` 只向 8892 发送 ServoJ，`read()` 只从 8893/8894
  的线程缓存读取最新反馈。每只选中手臂各有一个 8893/8894 状态读取线程和一个 8892 发送连接；
  10003 仍只保留一个连接，用于生命周期和设置。
- 10003 状态机等待只发生在生命周期回调中：启动准备整体最多 60 s，复位确认最多 10 s，激活和
  去使能每段状态等待最多 30 s；ServoJ 启动确认最多 2 s。
- 周期中不查询 FSM、急停/安全信号或机器人状态接口；8893/8894 只提供位置、速度等运动状态，
  不包含急停、故障码或完整 FSM。

### 9. 重要设计说明

#### 9.1 关节与接口约定

| 项目 | 要求 |
| --- | --- |
| 关节数量 | 单臂 7 个，双臂 14 个 |
| 关节名 | 单臂 `joint1..7`；双臂 `left_joint1..7`、`right_joint1..7` |
| 命令接口 | 每个关节恰好一个 `position` |
| 状态接口 | 每个关节为 `position`，或 `position`+`velocity`（顺序固定） |
| 一致性 | 所有关节的状态接口数量和顺序必须一致 |

- 不支持的关节名、数量不对、命令接口不是单个 `position`，或状态接口不是上述两种组合，
  都会在 `on_init` 报错并拒绝加载。
- 真机 Xacro 声明位置、速度状态接口；仿真 Xacro 的 `effort` 状态接口由仿真硬件使用，不要
  和真机插件一起加载。
- 插件不读取 URDF 限位；限位来自控制柜 SDK 的 `ReadMaxRange_nJ`。

#### 9.2 位置范围与命令裁剪

- `on_configure` 调用 `ReadMaxRange_nJ` 读取每只选中手臂的关节范围，SDK 返回度，插件
  换算为弧度；范围必须是有限值且上下限顺序正确。
- 启动位姿检查使用原始范围；命令接口使用范围两端各内缩 3° 后的边界：
  `command_lower = lower + 3°`、`command_upper = upper - 3°`。若范围宽度不足以容纳两侧
  各 3° 的边距，初始化失败。
- `write()` 在发送整组命令前检查有限值并逐个关节裁切；实测反馈不裁切。

#### 9.3 周期数据流与时序

- `on_configure` 通过 10003 读取型号、关节范围和初始反馈；`on_activate` 建立高速链路后才
  进入周期模式。
- `read()`：从 8893/8894 后台线程缓存中取每个选中手臂的最新帧；把位置和速度换算为弧度，
  校验有限值后写入状态接口。最新帧超过 100 ms 或状态流失败时本次读取失败并锁存故障。
- 8893/8894 是控制器主动推送的只读 TCP 状态流，客户端连接后不需要发送请求，也不发送确认；
  状态帧会连续到达，必须持续接收并解析，因此每只选中手臂由专用线程处理。
- `write()`：读取命令接口；校验有限值并按关节范围裁切；向每只选中手臂的 8892 连接发送原始
  `PushServoJ` 文本帧。8892 无应答，发送失败才会从发送调用返回错误；控制柜是否接受命令只能
  由运行状态和启动确认间接判断。
- 正常周期不调用 10003，不进行逐周期 SDK 读取；没有目标队列、自动重试或状态流自动重连。
  读取失败或 8892 发送失败会锁存故障、请求停止，之后的 `read()`/`write()` 返回 ERROR，
  直到重新激活。
- 随包 YAML：`controller_manager` 和 `ocs2_arm_controller` 为 250 Hz；MPC 频率均为 100 Hz。
  高速读写节奏跟随 `controller_manager`；8892 启动参数固定为增益 4000、前瞻
  0.05 s、模式 1。修改频率需要重启硬件组件。

#### 9.4 生命周期与状态机

| 回调 | 行为 |
| --- | --- |
| `on_init` | 解析 `device_ip`、`type`，校验 IPv4、关节数量和接口；不连接设备 |
| `on_configure` | 缓存接口句柄；建立 HRIF 连接；读取 FSM，按需执行一次复位、重新上电、控制器初始化，直到 `Disabled(24)` 或 `Standby(33)`；校验左右型号 `HY7_L`/`HY7_R`；读取选中臂关节范围；读取一次反馈 |
| `on_activate` | 检查启动位姿；FSM 为 `Disabled(24)` 时 `GrpEnable(0,0)`，为 `Standby(33)` 时跳过使能；等待 FSM 进入 `Standby(33)`；打开 8892/8893/8894 并等待状态流；对选中臂通过 8892 启动 ServoJ 并保持，直到每臂确认进入 FSM 25；同步首帧保持命令 |
| `on_deactivate` | 通过 8892 发送 `StopServo`，关闭高速链路；`GrpStop` 已启动手臂，等待 FSM 回到 `Standby(33)`；`GrpDisable(0,0)`，等待进入 `Disabled(24)` |
| `on_cleanup` / `on_shutdown` / `on_error` | 先执行关闭流程（停止、等待状态、去使能），再断开 HRIF 连接 |
| `read()` | 读取 8893/8894 状态流缓存并发布状态；过期或失败则锁存故障 |
| `write()` | 校验并裁切命令，通过 8892 下发 ServoJ；发送失败则锁存故障并请求停止 |

启动准备顺序（`on_configure`）：

```text
HRIF_Connect（端口固定 10003）
ReadCurFSMFromCPS
若处于可复位错误状态：读急停/安全信号 → GrpReset → 等待离开错误（最多 10 s，只尝试一次）
FSM=2 / 7 / 14：Connect2Box / Electrify / Connect2Controller
轮询 FSM 直到 Disabled(24) 或 Standby(33)    整体最多 60 s
校验 HY7_L / HY7_R 型号
ReadMaxRange_nJ → 关节范围
读取一次反馈
```

激活顺序（`on_activate`）：

```text
启动位姿检查（原始范围）
FSM=24：GrpEnable(0,0)；FSM=33：跳过使能
ReadCurFSMFromCPS 每 20 ms 轮询      最多 30 s，目标 Standby(33)
打开每只选中臂的 8892 连接和 8893/8894 状态流
等待每只选中臂收到 2 帧有效状态       3 s 超时
读取状态流位置；8892 发送 StartServo 和首个保持目标
持续发送保持命令，逐臂查询 FSM         最多 2 s，目标 ServoJ FSM 25
重新读取状态流位置 → 同步 position 命令接口 → 再发送保持目标
```

关闭顺序：

```text
对已启动手臂通过 8892 发送 StopServo
等待 20 ms 后关闭 8892 和 8893/8894
对每个 started_ 手臂调用 10003 GrpStop
等待共享状态机回到 Standby(33)        若已 Disabled(24) 则跳过
GrpDisable(0,0)
等待共享状态机进入 Disabled(24)       最多 30 s
```

- `GrpStop` 仍在 10003 上确认；StopServo 没有应答，只作为高速通道的主动停止。
- 双臂关闭时，左臂 `GrpStop` 已接受而右臂返回 `40102`，状态机处于 `Stopping(27)`；该情况
  由 `SecondStateRejection` 处理，不视为额外失败，最终仍按 FSM 确认去使能。
- 状态等待超时、`GrpDisable` 被拒绝或 FSM 读取失败会记录当前 FSM 并返回失败；此时不应
  假设机械臂已经去使能。
- `GrpEnable` 只有被接受后才会标记待关闭；`GrpEnable` 本身失败时不会尝试 `GrpDisable`。

#### 9.5 错误处理与状态机

| 类型 | 表现 | 处理 |
| --- | --- | --- |
| SDK/网络 | `39500`～`39505` 等返回码 | 10003 生命周期/设置调用失败；检查 IP、10003、网络、连接状态和 SDK 版本；不会据此判断机器人是否有告警 |
| 命令状态拒绝 | `20018`、`40102` 等 | 表示当前 FSM 不允许执行该命令；读取 FSM，确认并切换到允许的状态 |
| 未使能 | `20020` | 确认控制器已经使能并进入 `Standby(33)` |
| 周期高速链路失败 | 8893/8894 状态流过期或断开；8892 发送失败 | 锁存故障、请求停止；`read()`/`write()` 返回 ERROR |
| ServoJ 启动无应答 | 8892 `StartServo` 未使选中臂进入 FSM 25 | 2 s 超时后关闭流程；读取 FSM 和状态流日志排查 |
| 状态机等待失败 | FSM 超时或读取失败 | 记录当前 FSM，关闭流程失败；需要现场处理后重新激活 |
| 启动恢复 | FSM=5/10/12/17/21/22/40/52 | 急停/安全光幕信号已恢复时尝试一次 `GrpReset`，等待离开错误状态；不重复尝试 |
| 启动上电/初始化 | FSM=2/7/14 | 安全信号已恢复时调用 `Connect2Box`/`Electrify`/`Connect2Controller`，轮询到 `Disabled(24)` 或 `Standby(33)` |

- 控制器状态机由双臂共享；任一臂执行运动前都必须处于 `Standby(33)`。
- 驱动不调用 `ReadRobotState`；只在启动准备阶段读取 `ReadEmergencyInfo` 和 FSM，周期中
  不查询这些状态，因此不能把驱动当作急停/安全回路监控。
- 驱动只在启动准备阶段尝试一次复位和按需上电/初始化；运行中的故障不会自动复位或自动
  重新激活。发生故障后需要重新验证现场安全状态，再重新启动或重新激活硬件组件。

#### 9.6 安全边界与访问要求

- 运行中驱动会通过 8892 发送 ServoJ，关闭时发送 `StopServo` 并在 10003 上请求 `GrpStop`
  和 `GrpDisable`；启动准备阶段在急停/安全信号已恢复的前提下，可能调用 `GrpReset`、
  `Connect2Box`、`Electrify`、`Connect2Controller`。不修改速度倍率，不释放抱闸，不做自动重启。
- 启动自动动作会真实改变控制器供电和机器人状态，启动前必须确认工作空间无人并保持急停
  可用；驱动不会替代现场安全确认。
- 去使能流程会等待 FSM 进入 `Disabled(24)`，但这只是软件侧状态确认，不能证明物理抱闸已经
  锁住；仍必须按现场流程检查。
- `GrpStop` 和 `GrpDisable` 的返回码、FSM 状态和停止命令都可能受上层轨迹或外部急停影响；
  停止过程中不要再次发送运动命令。
- 驱动只使用 BoxID 0 连接，不提供文件锁或进程间互斥；必须保证同一控制柜只运行一个
  控制进程。

### 10. 全部参数说明

#### 10.1 `<hardware>` 参数

| 插件参数 | 来源 | Xacro 默认值 | 说明 |
| --- | --- | --- | --- |
| `device_ip` | launch `hardware_device_ip` → Xacro `device_ip` | `192.168.0.10` | 控制器 IPv4 地址，必填。必须是明确的单播地址；0 地址、组播地址和广播地址会被拒绝。控制端口固定为 10003，高速端口固定为 8892/8893/8894 |
| `type` | launch `type` → Xacro 拓扑 → `arm_config` | `dual` | 插件控制拓扑：`dual`、`left`、`right`。`type` 同时影响机器人描述 |

插件没有暴露其他 `<hardware>` 参数，也没有动态 ROS 参数。

#### 10.2 启动与 Xacro 参数

| 参数 | 默认值 | 作用 |
| --- | --- | --- |
| `robot:=hy7` | 演示入口默认 `cr5` | 选择 HY7 描述，启动 HY7 时必须显式指定 |
| `type:=dual` | HY7 Xacro 默认 `dual` | 拓扑选择：`dual`、`left`、`right`（Xacro 还接受 `none` 作为模型选项） |
| `variant:=` | 空 | 单臂必须为 `single`；双臂保持为空 |
| `hardware:=mock_components` | `mock_components` | `real`、`mock_components`、`isaac`、`gz`；插件只处理 `real` |
| `hardware_device_ip:=192.168.0.10` | `192.168.0.10` | 控制器地址，仅真机有效 |
| `max_velocity:=3.14159` | π rad/s | HY7 Xacro 的关节速度上限描述参数，插件不读取该值 |
| `left_type` / `right_type` / `ft` / `left_ft` / `right_ft` | `none` | 当前 HY7 不支持夹爪或外部力传感器，必须保持 `none` |
| `tcp_offset_xyz` / `tcp_offset_rpy` 等 | 空 | 当前 HY7 固定使用厂家 `end_link` 末帧，不支持自定义 TCP 偏置 |

#### 10.3 控制频率与 YAML 参数

| 配置 | 随包 YAML | 说明 |
| --- | --- | --- |
| `controller_manager.update_rate` | 250 Hz | 硬件 `read`/`write` 周期，也是 8892 下发和 8893/8894 取反馈的节奏 |
| `ocs2_arm_controller.update_rate` | 250 Hz | 控制器读取和发送命令的频率 |
| `ocs2_arm_controller.mpc_frequency` | 100 Hz | MPC 频率，双臂和单臂配置中均为 100 Hz |

插件不再向控制柜传 ServoJ 周期；8892 的启动参数由 `constants.hpp` 中的增益、前瞻时间和模式
固定。高速写周期等于 controller_manager 调用 `write()` 的周期。修改频率后需要重启硬件组件，
不能只切换控制器参数。

#### 10.4 内部常量与固定值

| 项目 | 值 | 说明 |
| --- | --- | --- |
| 主控制/设置端口 | `10003` | HRIF/CPS SDK 连接：连接、FSM、使能、范围读取和停止设置 |
| ServoJ 写入端口 | `8892` | 每只选中手臂一条 TCP 连接；无应答 |
| 状态读取端口 | `8893`（左）/`8894`（右） | 每只选中手臂一条 TCP 连接，持续推送高速状态 |
| BoxID | `0` | HRIF SDK 只使用一个 BoxID 0 连接 |
| 命令范围边距 | `3°`（`3 * π / 180 rad`） | 每个关节的指令上下限在控制柜返回范围两端各向内收缩 3° |
| ServoJ 启动参数 | 增益 `4000`、前瞻 `0.05 s`、模式 `1` | 写入 8892 的 `StartServo` 命令；不再传入 ServoJ 周期 |
| ServoJ 指令格式 | 7 个关节角度 + 3 个 0 填充 | 写入 8892 的 `PushServoJ` 每帧按 10 轴组织 |
| 状态帧格式 | 16 字节帧头 + 1744 字节数据区 | 兼容 1732 字节旧版数据区；位置偏移 400、速度偏移 480 字节 |
| 状态反馈过期 | `100 ms` | 最新有效帧超过该时间即判定状态流失效 |
| 状态流启动条件 | 3 s 内至少收到 2 帧有效数据 | 每只选中手臂分别确认；10003 不参与周期状态读取 |
| ServoJ 启动确认 | 最多 2 s，每 10 ms 查询 FSM 并发送保持命令 | 每只选中手臂需确认 FSM 25（ServoJ） |
| `StopServo` 后等待 | `20 ms` | 随后关闭 8892 和 8893/8894，再走 10003 停止/去使能 |
| 高速连接超时 | 2 s | 8892/8893/8894 建立 TCP 连接的超时 |
| 启动准备总等待 | 最多 `60 s`，轮询 `20 ms` | 从读取 FSM 到进入 `Disabled(24)` 或 `Standby(33)` |
| 复位确认等待 | 最多 `10 s`，轮询 `20 ms` | 复位只尝试一次 |
| 启动自动动作 | `GrpReset` / `Connect2Box` / `Electrify` / `Connect2Controller` | 执行前读取急停/安全光幕信号 |
| Standby/Disabled 等待 | 每项最多 `30 s`，轮询 `20 ms` | 生命周期状态机等待上限 |
| 支持的平台 | Linux x86_64 | CMake 配置阶段检查；其他平台直接报错 |

以上端口、状态帧布局、ServoJ 启动参数、反馈过期时间和连接/启动等待常量集中定义在
`include/huayan_ros2_control/constants.hpp`，文件中带有中文注释；修改时需同步更新本表。
表中的“旧版”仅指 8893/8894 状态流的历史帧布局（缺少 nFtState、数据区 1732 字节），
不表示支持只用 10003 端口的旧控制方式；当前插件没有 10003 周期读写的回退路径。

#### 10.5 SDK 与 CMake 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `HUAYAN_SDK_ROOT` | `<package>/external/hy7_cpp_examples` | SDK 根目录，需包含 `samples/HR_Pro.h` 和 `lib/Linux/x86_64/libHR_Pro.so` |
| SDK 版本 | HuayanRobotLibrary-C++ V1.0.18.0 | 头文件和库版本必须配套；校验和见 `external/SHA256SUMS` |

### 11. 编译与自检

#### 11.1 编译

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select huayan_ros2_control --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

需要覆盖 SDK 时参考[编译安装](#1-编译安装)中的 `-DHUAYAN_SDK_ROOT` 示例。安装后插件库和
`libHR_Pro.so` 位于同一 `lib` 目录，通过 `$ORIGIN` 解析。

#### 11.2 Xacro 自检

真机双臂、真机单臂和仿真都可以先展开 Xacro：

```bash
xacro src/robot-descriptions-huayan/hy7_description/xacro/ros2_control/robot.xacro \
  ros2_control_hardware_type:=real type:=dual device_ip:=192.168.0.10 > /tmp/hy7_dual.urdf
xacro src/robot-descriptions-huayan/hy7_description/xacro/ros2_control/robot.xacro \
  ros2_control_hardware_type:=real type:=left variant:=single device_ip:=192.168.0.10 > /tmp/hy7_left.urdf
xacro src/robot-descriptions-huayan/hy7_description/xacro/ros2_control/robot.xacro \
  ros2_control_hardware_type:=mock_components > /tmp/hy7_mock.urdf
```

检查生成的 URDF 中 `<ros2_control name="HY7_System">` 的插件、`device_ip`、`type` 和关节
接口是否符合预期。

#### 11.3 插件加载自检

在 mock 或真机启动后可以检查硬件组件和接口：

```bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
```

真机应能看到 `HY7_System` 的 `position` 命令接口，以及配置的 `position`/`velocity` 状态
接口。

#### 11.4 真机检查建议

前置条件：两臂已支撑或处于安全姿态、工作空间无人、急停可用，控制器没有未解除的急停/报警，
并确认没有其他程序占用控制柜。

1. 先确认上位机或示教器显示控制器处于允许使能的状态，IP 和型号正确。
2. 以双臂 `hardware:=real` 启动，确认 10003 设置正常、8892/8893/8894 可连接，激活日志中
   没有 `StartServo FSM timeout`、`state stream`、`GrpEnable` 或 `GrpDisable` 失败；控制器
   FSM 进入 `ServoJ FSM 25`。
3. 确认 `/joint_states` 的位置和速度在持续更新，8893/8894 状态流持续到达，首帧保持稳定，
   没有明显漂移或抖动。
4. 通过 OCS2 控制器执行小幅 HOLD/运动，确认两臂动作方向和范围正常。
5. 按 `Ctrl+C` 或让硬件组件进入 `inactive`，确认 8892 已发送 `StopServo`、高速链路已关闭、
   日志中没有 `disable failed`，并在上位机确认 FSM 进入 `Disabled(24)`（或按现场状态确认
   已经去使能）。
6. 单臂测试时同时确认未被控制的另一只手臂的状态和安全空间，因为使能是共享的。
7. 任何失败都先记录日志中的 FSM 和返回码，不要跳过现场检查直接重启。

#### 11.5 相关文档

- HY7 模型、OCS2 配置、launch 示例和真机检查表：
  `src/robot-descriptions-huayan/hy7_description/README.md`
- 厂家 SDK 的版本、平台目录、校验和与 CMake 覆盖方式：[external/README.md](external/README.md)
- 厂家机器人文档：https://docs.huayan-robotics.com/robotdocs/
- 控制器上位机：http://192.168.0.10/dist/
- 公共机器人部件和通用 launch 工具：`src/robot-descriptions-common/README.md`

---

## 三、开发注意事项与限制

### 12. 开发注意事项

- **安全边界不要随意修改**：驱动运行中不自动复位、不急停、不改速度倍率、不释放抱闸；
  只在 `on_configure` 启动准备阶段、急停/安全光幕信号已恢复时尝试一次复位和按需上电、
  初始化。改变这些流程前必须评估现场风险，并同步更新 README、Xacro 和测试清单。
- **周期路径保持简单**：`read()`/`write()` 不再同步调用 10003 SDK；`write()` 只发送 8892
  ServoJ，`read()` 只读取 8893/8894 线程缓存。不要在其中加入状态机轮询、额外阻塞、动态内存
  分配或长时间等待。FSM 轮询只在生命周期回调和 ServoJ 启动确认中进行；状态读取线程只做
  TCP 接收、解析和最新值缓存。
- **端口职责固定**：10003 只用于连接、状态机、使能/去使能和设置；8892 每只选中手臂一条
  连接；8893/8894 每只选中手臂一个只读状态流。不要在周期中增加第二条 10003 连接，也不要
  改写高速协议常量。驱动不提供进程互斥，现场必须保证只有一个控制进程。
- **状态机是共享的**：双臂和单臂都操作同一个控制器 FSM。任何运动命令前都必须确认
  `Standby(33)`；停止后必须等待回到 `Standby(33)`，去使能后等待 `Disabled(24)`，不要把
  `GrpEnable`、`GrpStop` 或 `GrpDisable` 的成功返回误当成状态已经到位。
- **单位换算保持单一入口**：10003 SDK 的关节范围和 8893/8894 状态帧都使用度；读取层统一
  换算为弧度，写 ServoJ 时再统一换算为度。不要在 `read`/`write` 中引入第二套换算。
- **范围裁切按控制柜值**：`ReadMaxRange_nJ` 是唯一的范围来源；每个关节的指令边界在原始
  范围两端各收缩 3°（常量 `kCommandLimitMargin`），需与文档、模型和测试保持一致。驱动
  不实现速度/加速度/加加速度限制。
- **关节接口必须严格匹配**：不要声明强制力/速度控制或在真机接口中加入 `effort`；修改
  Xacro 关节命名、数量和状态接口时必须同步修改插件校验和 README。
- **错误处理不要吞掉安全语义**：`GrpEnable` 失败时不要保留待去使能状态；停止/去使能失败
  要保留失败并打印 FSM，不能静默成功。状态机等待失败后应按失败返回，不能自动假定机械臂
  已经停止或去使能。启动自动动作必须先读取急停/安全光幕信号，并确认状态迁移后再继续；
  不要把 `GrpEnable`、`GrpStop`、`GrpDisable` 或 `GrpReset` 的成功返回当成状态到位。
- **日志只保留有诊断价值的信息**：成功路径不要打印 INFO，命令裁剪告警使用节流；失败日志
  应包含 SDK 返回码、操作名和 FSM。不要在实时周期打印未节流的日志。
- **常量和参数同步**：端口、状态帧布局、ServoJ 启动参数和时序常量统一定义在
  `constants.hpp`；修改后同步更新本文档的参数表。修改 `<hardware>` 参数、launch/Xacro 映射
  或 YAML 频率时，同步更新 `hy7_description` 的 Xacro、控制器 YAML 和本文档。
- **SDK 更新要成套**：替换 `HR_Pro.h`、Linux 运行库、`SHA256SUMS`、`external/README.md`
  和 CMake 检查要保持同一发布件版本；当前仅构建 Linux x86_64。
- **没有离线单测**：当前依赖编译、Xacro 展开、插件加载和真机检查。修改生命周期、状态机或
  停止流程后，必须按真机检查建议验证，不能只凭编译通过判断。

### 13. 目前限制

- 只支持 Linux x86_64；厂家发布件中的 Windows 库仅归档，不参与构建或运行。
- 只实现关节位置控制，不支持 MIT/PV/PF 控制模式、力矩控制、夹爪、外部力传感器、抱闸控制、
  速度倍率、拖动示教或运行中切换控制模式。
- 启动准备只尝试一次复位，只处理可复位错误状态以及 `BoxDisconnected`/`Blackout`/
  `ControllerDisconnected`；急停或安全光幕信号仍有效、控制器处于示教/自由驱动/程序运行/
  机器人运动等状态时会拒绝启动。启动准备最多阻塞 60 s。
- 单臂模式仍需要控制柜两侧型号可读并共享使能，不能只让控制柜给单臂上电；实际使能范围由
  控制柜决定。
- 周期中不监控急停、安全 IO、碰撞或其他报警；8893/8894 状态流不包含这些信息，也不能
  替代 10003 的 FSM/安全查询。安全事件可能不会立刻反映到驱动状态。
- 不去使能确认物理抱闸；FSM 进入 `Disabled(24)` 只是控制柜状态确认，不能替代现场检查。
  去使能失败时机械臂可能仍处于使能状态。
- 不实现轨迹插值、速度/加速度/加加速度限制、跟踪误差保护或在线自碰撞检查。命令只在发送前
  按位置范围裁切；上层必须自行保证速度和轨迹安全。
- 周期读取使用 8893/8894 线程缓存，写入使用 8892 无应答套接字，没有硬实时保证；8892
  指令被控制柜状态机接受与否不能逐条确认。状态流默认约 250 Hz，最新帧超过 100 ms 会判定
  失效。ServoJ 带负载时序、看门狗行为和物理抱闸状态仍未完成独立验证。
- 运行中没有目标队列、自动重试或高速链路自动重连；启动阶段只做一次有条件的复位/上电/
  初始化，高速链路失败仍会锁存故障并需要重新激活。
- FSM 等待超时硬编码为启动准备 60 s、复位确认 10 s、激活和去使能每段 30 s；控制柜启动
  较慢或现场状态切换较慢时可能不足。
- 启动自动复位/上电只能检查急停/安全光幕信号，无法确认现场人员、障碍物或维护状态；
  启动前必须由现场确认安全。
- 当前仓库没有随包自动化单元测试；验证依赖编译、Xacro 展开、插件加载和真机检查。

## 许可证

本包为专有许可证，见 `package.xml`。厂家 SDK 文件或安装目录的分发受厂家条款约束，详见
[external/README.md](external/README.md)。

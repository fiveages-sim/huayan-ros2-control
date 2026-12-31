# huayan_ros2_control

华沿（Huayan）HY7 单臂/双臂机械臂的 ROS 2 Jazzy `ros2_control` 硬件插件，插件名为
`huayan_ros2_control/HuayanHardware`。默认通过 10003 SDK 管理连接、状态机和使能，并通过
8892 下发 ServoJ、通过 8893/8894 读取高速状态。通过 `arm_ctrl_mode` 可选开启关节阻抗或
笛卡尔阻抗模式；该模式所需的部分控制器指令尚未收录在随包的厂家 SDK 中，由本包通过额外
的一条 10003 IF 连接直接发送。

## 目录

- [一、使用](#一使用)
  - [1. 编译](#1-编译)
  - [2. 启动](#2-启动)
  - [3. 重要启动参数](#3-重要启动参数)
- [二、开发说明与注意事项](#二开发说明与注意事项)
  - [4. 程序结构](#4-程序结构)
  - [5. 高速端口](#5-高速端口)
  - [6. 自封装阻抗指令](#6-自封装阻抗指令)
  - [7. 固件版本及兼容性](#7-固件版本及兼容性)
  - [8. 全部参数](#8-全部参数)
  - [9. 生命周期与状态机](#9-生命周期与状态机)
  - [10. 开发注意事项](#10-开发注意事项)
  - [11. 目前限制](#11-目前限制)

---

## 一、使用

### 1. 编译

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select huayan_ros2_control --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

本包自带厂家 SDK（V1.0.18.0，Linux x86_64）。需要改用工作空间外的 SDK 时，追加
`-DHUAYAN_SDK_ROOT=/path/to/sdk_root`；该目录需包含 `samples/HR_Pro.h` 和
`lib/Linux/x86_64/libHR_Pro.so`。

### 2. 启动

启动前确认：控制柜已上电、网络可达、两臂工作空间清空、急停可用，并且没有其他程序占用
控制柜。控制柜的使能与状态机由双臂共享，单臂模式也会使能双臂。

不接真机时：

```bash
ros2 launch ocs2_arm_controller demo.launch.py robot:=hy7 hardware:=mock_components
```

真机默认位置控制（双臂；单臂追加 `type:=left variant:=single`，右臂用 `type:=right`）：

```bash
ros2 launch ocs2_arm_controller demo.launch.py \
  robot:=hy7 type:=dual hardware:=real \
  hardware_device_ip:=192.168.0.10
```

真机关节阻抗：

```bash
ros2 launch ocs2_arm_controller demo.launch.py \
  robot:=hy7 type:=dual hardware:=real hardware_device_ip:=192.168.0.10 \
  hardware_arm_ctrl_mode:=JOINT_IMPEDANCE \
  hardware_joint_kp:=40,40,40,40,40,40,40 \
  hardware_joint_kd:=8,8,8,8,8,8,8
```

真机笛卡尔阻抗：

```bash
ros2 launch ocs2_arm_controller demo.launch.py \
  robot:=hy7 type:=dual hardware:=real hardware_device_ip:=192.168.0.10 \
  hardware_arm_ctrl_mode:=CART_IMPEDANCE hardware_impedance_app:=3003 \
  hardware_cartesian_kp:=2500,2500,2500,20,20,20 \
  hardware_cartesian_kd:=100,100,100,5,5,5 \
  hardware_nullspace_enabled:=true
```

`hardware_*` 参数去掉 `hardware_` 前缀后由 HY7 Xacro 写入 `<hardware>` 块，再由插件读取。
阻抗模式在硬件组件初始化时确定，修改参数后需要重启硬件组件。默认增益取自厂家示例，
可能需要在带负载、实际姿态下重新整定；首次使用请从小幅目标开始并准备按急停。

结束控制：

```bash
# 在启动终端按 Ctrl+C；或让硬件组件进入非活动状态
ros2 control set_hardware_component_state HY7_System inactive
```

停止后到现场确认两臂静止且已去使能。

### 3. 重要启动参数

| 启动参数 | 默认值 | 说明 |
| --- | --- | --- |
| `robot:=hy7` | 演示入口默认 `cr5` | 启动 HY7 时必须显式指定 |
| `type:=dual` | `dual` | 拓扑：`dual`、`left`、`right` |
| `variant:=single` | 空 | 单臂必须指定；双臂保持为空 |
| `hardware:=real` | `mock_components` | 真机使用 `real` |
| `hardware_device_ip:=192.168.0.10` | `192.168.0.10` | 控制器 IPv4 地址 |
| `hardware_arm_ctrl_mode:=position` | `position` | `POSITION`、`JOINT_IMPEDANCE`、`CART_IMPEDANCE`，不区分大小写 |
| `hardware_impedance_app:=0` | `0` | `0` 自动：关节用 `2002`，笛卡尔用 `3003`；笛卡尔也可指定 `3001`/`3002` |
| `hardware_joint_kp:=20,...` | 7 个 20 | 关节阻抗 K，7 个值或 14 个值（左臂后右臂） |
| `hardware_joint_kd:=5,...` | 7 个 5 | 关节阻抗 D，格式同上 |
| `hardware_cartesian_kp:=2500,2500,2500,20,20,20` | 6 个值 | 笛卡尔阻抗 K，6 个值或 12 个值（左臂后右臂） |
| `hardware_cartesian_kd:=100,100,100,5,5,5` | 6 个值 | 笛卡尔阻抗 D，格式同上 |
| `hardware_nullspace_enabled:=true` | `true` | 笛卡尔模式的零空间开关 |
| `hardware_nullspace_kp:=2,...` | 7 个 2 | 零空间 K，7 个值或 14 个值（左臂后右臂） |
| `hardware_nullspace_kd:=1,...` | 7 个 1 | 零空间 D，格式同上 |

增益必须为非负数；笛卡尔 K 上限 7000、D 上限 300（与厂家脚本校验一致）。只使用当前
模式对应的增益。关节阻抗固定使用 mode 2 / app 2002；笛卡尔阻抗使用 mode 3，支持
3001（位置优先投影）、3002（姿态优先投影）和 3003（普通六维阻抗）。

`arm_ctrl_mode` 的 Xacro/硬件参数默认值为小写 `position`；`POSITION`、`JOINT_IMPEDANCE`、
`CART_IMPEDANCE` 均不区分大小写。launch 参数名是 `hardware_arm_ctrl_mode`。

---

## 二、开发说明与注意事项

### 4. 程序结构

```mermaid
flowchart LR
  CMD["上层控制器 update()"] --> W["write()"]
  W -->|"PushServoJ / 8892"| CPS["HY7 控制柜"]
  CPS -->|"8893 / 8894 二进制状态流"| STREAM["状态读取线程"]
  STREAM --> R["read()"]
  R --> UP["控制器 / joint_state_broadcaster"]
  SDK["HRIF SDK / 10003"] --> CPS
  RAW["RawIfClient / 10003"] -->|"阻抗配置与启停"| CPS
```

主要文件：

```text
include/huayan_ros2_control/
  constants.hpp              # 端口、状态帧布局、ServoJ 和超时常量
  huayan_hardware.hpp        # ros2_control 适配层
  command.hpp                # Hy7Commander、Fsm、状态通道
  impedance.hpp              # 阻抗配置、参数解析和命令客户端
  raw_if_client.hpp          # 10003 ASCII IF 请求/应答封装
  tcp_socket.hpp             # TCP 连接、超时和发送 helper
src/
  huayan_hardware.cpp
  command.cpp
  impedance.cpp
  raw_if_client.cpp
  tcp_socket.cpp
```

- `HuayanHardware` 继承 `hardware_interface::SystemInterface`，负责生命周期、关节接口和
  `read()`/`write()`。
- `Hy7Commander` 持有控制柜状态、SDK 连接、8892/8893/8894 高速链路和 FSM 操作；它是
  `HuayanHardware` 的内部实现，不是独立的 ROS 节点。
- `ImpedanceClient` 只在启用阻抗模式时建立第二条 10003 连接，发送厂家的文本命令序列并
  管理力控启停；`RawIfClient` 负责分帧和 `OK`/`Fail` 校验。

### 5. 高速端口

| 端口 | 方向/协议 | 用途 |
| --- | --- | --- |
| `10003` | SDK TCP，ASCII | 连接、型号/范围、FSM、急停读取、使能/停止/去使能；另有一条仅阻抗模式使用的原始文本连接 |
| `8892` | 上位机 → 控制柜，ASCII，无应答 | 每只选中手臂一条连接，发送 `StartServo`、`PushServoJ`、`StopServo` |
| `8893` / `8894` | 控制柜 → 上位机，二进制状态流 | 左臂/右臂持续推送位置、速度等状态 |

8892 的启动参数固定为增益 `8000`、前瞻 `0.05 s`、模式 `1`。`PushServoJ` 按 10 轴格式
发送，HY7 使用前 7 轴、后补 3 个 0；下发周期跟随 `controller_manager` 的 `read()`/
`write()` 周期（随包 YAML 为 250 Hz）。8892 没有应答，发送成功不代表控制柜已接受；
ServoJ 是否生效通过 10003 查询 `FSM=25` 间接确认。

8893/8894 是主动推送的只读流，客户端连接后不需要发送查询。当前帧格式为 16 字节帧头
（magic `0x5242544C`、消息长度、数据长度、控制器周期）+ 1744 字节数据区，并兼容 1732
字节的旧版数据区；前 7 个关节的实际位置在数据区偏移 400 字节处，速度为 480 字节处，
均为度。当前实测约 245 Hz。每只选中手臂由独立线程接收并解析，最新帧超过 100 ms 未更新
即判定状态流失效。状态流只含运动状态，不含急停、安全 IO、故障码或完整 FSM。

### 6. 自封装阻抗指令

随包 SDK（V1.0.18.0）没有封装本次新增的 `SetImpControlMode`、`SetImpControlLabel`、
`SetImpControlParams` 和 `SetNullSpaceImpParams`。`Start/StopJointForceControlMode` 与
`SetJointImpFixedPosFromActual` 虽有旧 SDK 函数，但本包选择在同一条原始 IF 连接上顺序
发送整组命令，以便逐条校验应答并保证顺序。

阻抗模式通过 `RawIfClient` 在独立的 10003 TCP 连接上发送逗号分隔、分号结束的 ASCII 文本；
每条命令等待 `;` 结尾的应答，要求命令名匹配且第二个字段为 `OK`，连接/应答超时为 2 s。
命令只在硬件组件激活和停止路径使用，不进入周期实时路径。

| 命令 | 用途 |
| --- | --- |
| `StopJointForceControlMode,<arm>,;` | 停止力控；配置前和退出时发送 |
| `SetImpControlMode,<arm>,<mode>,<app>,;` | 选择 mode 2（关节）或 mode 3（笛卡尔）及 app |
| `SetImpControlLabel,<arm>,<label>,<0/1>,;` | 打开/关闭各力控模块标签 |
| `SetImpControlParams,<arm>,<mode>,<K...>,<D...>,;` | 下发关节或笛卡尔阻抗增益 |
| `SetJointImpFixedPosFromActual,<arm>,;` | 关节模式：以当前实际位置作为初始目标 |
| `SetNullSpaceImpParams,<arm>,<enabled>,<target...>,<K...>,<D...>,;` | 笛卡尔模式：零空间参数 |
| `StartJointForceControlMode,<arm>,;` | 启动力控 |

激活时的顺序（每只选中手臂）：

```text
StopJointForceControlMode
SetImpControlMode（关节 2/2002；笛卡尔 3/app）
SetImpControlLabel（除笛卡尔标签 10 外的模块开关）
SetImpControlParams（全部 K 在前，全部 D 在后）
关节：SetJointImpFixedPosFromActual
笛卡尔：SetNullSpaceImpParams → SetImpControlLabel(10, nullspace_enabled)
StartJointForceControlMode
```

标签默认值与厂家示例一致：关节模式打开 1、2、5～9、11、12，关闭 3、4、10；笛卡尔模式
打开 1～9、11、12，标签 10 等于 `nullspace_enabled`。零空间目标在激活时填入当前关节实际
角；厂家脚本说明笛卡尔模式下运行时会随 `commandJointPosition` 同步。

`impedance_app` 是 `SetImpControlMode` 的应用编号：关节阻抗只支持 `2002`，笛卡尔阻抗支持
`3001`/`3002`/`3003`；参数为 `0` 时按当前模式自动解析为 `2002` 或 `3003`。`nullspace_enabled`
只影响笛卡尔阻抗：`true` 时发送 `SetNullSpaceImpParams` 并令标签 10 为 1，`false` 时仍下发
零空间参数但关闭标签 10；对应的 K/D 由 `nullspace_kp`/`nullspace_kd` 指定。关节阻抗和
`POSITION` 模式忽略零空间参数。

参数校验：K/D 必须有限且非负；关节默认 K=20、D=5，笛卡尔默认 K=2500/2500/2500/20/20/20、
D=100/100/100/5/5/5，零空间默认 K=2、D=1。数值直接写入控制器，控制器不做单位换算。

生命周期集成：

- `on_activate` 在读取首帧反馈和初始目标后、通过 8892 启动 ServoJ 之前启动力控。
- `on_deactivate`/`on_error` 先发送 `StopJointForceControlMode`，再关闭 8892/8893/8894，
  最后执行原有的停止和去使能流程。
- 任一条原始 IF 命令被拒绝或超时都会使激活失败，并尝试停止已启动的力控；驱动不会在
  运行周期中查询或切换力控模式。
- `arm_ctrl_mode=POSITION` 时不建立原始 IF 连接，不发送任何本节命令，保持原有位置控制行为。

### 7. 固件版本及兼容性

阻抗模式依赖控制器支持的一组较新力控命令。厂家未给出最低版本号，本仓库的实测记录如下：

| 项目 | 更新前 | 当前已验证 |
| --- | --- | --- |
| CPS | `20260903` | `20261219` |
| controller | `80020` | `80020` |
| box | `6.9809.264` | `6.9809.264` |
| algorithm | `107` | `111` |
| firmware | `17236245` | `17236245` |
| `SetImpControlMode` | `Fail,20005,Invalid command` | `OK` |

更新前即使 `StopJointForceControlMode` 可用，`SetImpControlMode` 也会被拒绝；当前版本可
完成关节/笛卡尔模式配置、力控启停和 8892 `StartServo`/`PushServoJ` 组合。也就是说本次
更新在 `CPS`/`algorithm` 字段中体现，`firmware` 字段本身未变化。

验证范围：

- 已验证：两组 `SetImpControlMode` 配置命令；关节模式 Start/Stop；关节模式下 8892 持续
  发送 500 次 `PushServoJ`，J7 从 `-21.281°` 移动到 `+3.678°`，`commandJointPos` 跟随目标；
  仅通过 SDK 轮询状态。
- 已验证（独立测试）：8893/8894 各约 245.5 Hz、1744 字节数据区，位置和速度字段有效。
- 尚未验证：笛卡尔模式的完整 Start 和运动；力控模式与 8893/8894 持续读取在同一会话中的
  组合；零空间实际效果；不同增益/负载下的稳定性。生产使用前必须逐项确认。

当前随包 SDK 仍是 V1.0.18.0，不包含上述新增的配置命令；升级厂家 SDK 后若官方提供了对应接口，
可替换本包的自封装命令并同步更新本节。

### 8. 全部参数

#### 8.1 `<hardware>` 参数

| 参数 | 来源 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `device_ip` | `hardware_device_ip` | `192.168.0.10` | 控制器 IPv4，必须是明确单播地址 |
| `type` | `type` | `dual` | 插件控制拓扑：`dual`、`left`、`right` |
| `arm_ctrl_mode` | `hardware_arm_ctrl_mode` | `position` | `POSITION`、`JOINT_IMPEDANCE`、`CART_IMPEDANCE`，不区分大小写 |
| `impedance_app` | `hardware_impedance_app` | `0` | `0` 自动：关节 `2002`、笛卡尔 `3003`；笛卡尔支持 `3001`/`3002`/`3003` |
| `joint_kp` / `joint_kd` | 对应 `hardware_*` | 20 / 5（每关节） | 关节 K/D，7 个值广播双臂或 14 个值（左、右） |
| `cartesian_kp` / `cartesian_kd` | 对应 `hardware_*` | 2500/2500/2500/20/20/20；100/100/100/5/5/5 | 笛卡尔 K/D，6 个值广播或 12 个值（左、右） |
| `nullspace_enabled` | `hardware_nullspace_enabled` | `true` | 笛卡尔零空间开关 |
| `nullspace_kp` / `nullspace_kd` | 对应 `hardware_*` | 2 / 1（每关节） | 零空间 K/D，7 个值广播或 14 个值（左、右） |

增益参数在 `on_init` 读取，不是动态 ROS 参数；修改后需重启硬件组件。单臂时 7 个（或笛
卡尔 6 个）值的数组作用于该臂；双臂时 7/6 个值同时广播给两臂，14/12 个值按左臂、右臂
顺序分配。

#### 8.2 控制频率与固定值

| 项目 | 值与说明 |
| --- | --- |
| `controller_manager.update_rate` | 随包 YAML 为 250 Hz，即硬件 `read()`/`write()` 周期 |
| `ocs2_arm_controller.update_rate` / `mpc_frequency` | 250 Hz / 100 Hz（随包双臂和单臂 YAML 一致） |
| 命令范围边距 | 0°（`kCommandLimitMargin`，当前不内缩；启动位姿仍要求位于原始范围内） |
| 状态流超时 | 最新有效帧超过 100 ms 判失效；启动要求 3 s 内至少 2 帧 |
| 连接/原始 IF 超时 | 2 s |
| ServoJ 启动确认 | 最多 2 s，进入 FSM 25 |
| 启动准备 | 整体最多 60 s；可复位错误只尝试一次；复位确认 10 s |
| 激活/去使能状态等待 | 每段最长 30 s |

#### 8.3 SDK 与 CMake

| 项目 | 默认/说明 |
| --- | --- |
| SDK 根目录 | `<package>/external/hy7_cpp_examples` |
| SDK 版本 | HuayanRobotLibrary-C++ V1.0.18.0；校验和见 `external/SHA256SUMS` |
| 平台 | 仅 Linux x86_64 |

### 9. 生命周期与状态机

**`on_configure`**：建立 HRIF SDK 连接；读取 FSM，必要时在急停/安全信号恢复的前提下尝试
一次复位，并按需执行上电/控制器初始化（最多 60 s）；校验 `HY7_L`/`HY7_R` 型号；读取关节
范围；读取一次反馈。急停/安全光幕仍有效、复位后仍报错或无法到达 `Disabled(24)`/`Standby(33)`
时拒绝配置。

**`on_activate`**：

```text
检查启动位姿和当前状态
FSM=24 → GrpEnable(0,0)；FSM=33 → 复用当前使能
等待共享状态机进入 Standby(33)（最多 30 s）
打开选中臂的 8892、8893/8894，等待 2 帧有效状态
读取状态流 → 计算激活目标
arm_ctrl_mode≠POSITION：发送原始 10003 阻抗配置并 StartJointForceControlMode
8892 发送 StartServo 和初始保持目标，等待每臂进入 FSM 25
重新读取反馈，同步 position 命令接口并下发保持目标
```

**`on_deactivate` / `on_error`**：先停止力控（仅当已启动），再对已启动 ServoJ 的手臂发送
`StopServo`、等待 20 ms 并关闭高速连接；随后在 10003 上对 `started_` 手臂执行 `GrpStop`，
等待共享状态机回到 `Standby(33)`，再执行 `GrpDisable(0,0)` 并等待 `Disabled(24)`。双臂
停止时，左臂已接受停止后右臂返回 `40102` 属于共享状态机的正常竞争，最终仍按 FSM 确认
去使能。

`read()`/`write()` 检测到故障时先停止力控并请求 `GrpStop`；随后进入 `on_error` 或去激活
流程时再执行上述完整关闭步骤。

`read()` 仅从 8893/8894 缓存取位置/速度；`write()` 仅校验并裁切目标，然后向 8892 发送
`PushServoJ`。运行周期不调用 10003，也不读取力控状态。

### 10. 开发注意事项

- **安全边界**：运行中不自动复位、不急停、不改速度倍率、不释放抱闸。仅在 `on_configure`
  且急停/安全光幕信号已恢复时尝试一次复位和按需上电/初始化。启动会自动改变控制器供电
  和机器人状态，现场必须确认工作空间并保持急停可用。
- **周期路径保持简单**：`read()`/`write()` 中不要加入 10003 调用、状态机轮询、额外阻塞、
  动态内存分配或长时间等待。8893/8894 只由后台线程解析并缓存。
- **端口职责**：10003 SDK 负责生命周期和常规设置；8892 每只选中臂一条连接；8893/8894
  每只选中臂一条只读状态流。阻抗模式额外建立一条 10003 原始连接，只在启动/停止路径使用。
  不要在周期中新增连接，也不要改写状态帧和 ServoJ 协议常量。
- **共享状态机**：双臂和单臂操作同一个控制柜 FSM。任何运动命令前必须确认 `Standby(33)`，
  停止后确认回到 `Standby(33)` 再去使能。`GrpEnable`/`GrpStop`/`GrpDisable` 的返回码只表示
  命令被接受，不代表状态已经到位。
- **单位**：SDK 范围、8893/8894 状态帧和 8892 ServoJ 使用度，驱动内部使用弧度；单位换算
  集中在读取层和 `pushServoJCommand`。
- **范围**：`ReadMaxRange_nJ` 是唯一范围来源。当前 `kCommandLimitMargin` 为 0（不内缩）；
  如果恢复内缩，必须同步更新文档和真机检查项。驱动不做速度/加速度/加加速度限制。
- **接口**：每个关节只能声明一个 `position` 命令接口，状态接口只能是 `position` 或
  `position`+`velocity`；不支持 `effort`。
- **错误处理**：SDK 错误码要保留操作名和 FSM；原始 IF 错误要保留命令和完整回包。激活
  失败时不要假定机器人已停止或去使能。阻抗模式启动失败、力控停止失败或状态等待失败都
  应记录现场可用的 FSM/回包信息。
- **日志**：成功路径避免周期性 INFO；只在激活时记录力控模式/应用编号，命令裁切告警使用
  节流，周期性路径不打印未节流日志。
- **参数同步**：端口、状态帧、ServoJ 参数、超时和命令边距集中在 `constants.hpp`；新增
  硬件参数时同步修改 Xacro、本文档和参数校验。
- **固件/SDK**：部分阻抗配置命令未包含在 SDK V1.0.18.0 中；替换 SDK 或固件后需要重新验证
  命令名、标签、增益范围和启动/停止顺序。`arm_ctrl_mode=POSITION` 时不发送新命令，可用于
  不支持力控命令的旧控制器。
- **验证**：本包没有自动化单元测试。修改生命周期、阻抗配置或停止流程后，至少完成编译、
  Xacro 展开、插件加载检查；涉及启动/停止或力控时必须按真机检查项验证。

### 11. 目前限制

- 仅 Linux x86_64。
- 阻抗模式只能在启动前通过参数选择，不支持运行中切换；不是动态 ROS 参数。
- 不支持 mode 1/9、关节 app 2001、笛卡尔 app 3004，也不提供外部夹爪、力传感器、
  速度倍率、抱闸控制或通用力矩命令接口。
- 运行周期不查询或监控力控状态；力控模式/标签/增益只在激活时下发，`StartJointForceControlMode`
  的返回码只能说明命令被接受，不能保证整个激活期间的力控状态。
- 笛卡尔模式依赖控制器已有的 `commandJointPosition` 作为参考；当前驱动未在启动力控前
  显式把该参考同步到当前实际位姿。笛卡尔模式的完整启动/运动，以及力控模式与 8893/8894
  持续读取同时运行，尚未完成实机验证；使用前必须逐项确认。
- 默认 K/D 沿用厂家示例，未针对当前负载和姿态整定；关节模式空载下已有数度重力下沉。
- 驱动不实现轨迹插值、速度/加速度/加加速度限制、跟踪误差保护或在线自碰撞检查；命令只在
  发送前按位置范围检查（当前不内缩）。
- 运行中没有目标队列、自动重试或高速链路自动重连；8892 无逐条应答，8893/8894 超时或
  8892 发送失败会锁存故障并需要重新激活。
- 去使能通过 FSM 状态确认，不代表物理抱闸已锁止，仍须现场确认。

## 许可证

本包为专有许可证，见 `package.xml`。厂家 SDK 文件或安装目录的分发受厂家条款约束，详见
`external/README.md`。

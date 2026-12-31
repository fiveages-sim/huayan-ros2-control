#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace huayan_ros2_control::constants
{
// 一个控制柜最多包含两只机械臂，HY7 每只机械臂有 7 个关节。
inline constexpr std::size_t kArmCount = 2;
inline constexpr std::size_t kJointCount = 7;
// 控制柜编号，当前整包只连接 BoxID 0。
inline constexpr unsigned kBoxId = 0;

// 10003：HRIF/CPS 主通道，用于连接、FSM、使能、范围读取和停止等机械臂设置。
inline constexpr std::uint16_t kControlPort = 10003;
// 8892：高速 ServoJ 写入通道，无应答。
inline constexpr std::uint16_t kServoPort = 8892;
// 8893/8894：左臂/右臂高速状态流，按机械臂 ID 索引，只读。
inline constexpr std::array<std::uint16_t, kArmCount> kStatePorts {8893, 8894};

// 状态流二进制帧头：magic、消息长度、数据长度、控制器周期。
inline constexpr std::uint32_t kStateMagic = 0x5242544CU;
inline constexpr std::size_t kStateHeaderBytes = 16;
// HY7 当前状态帧数据区长度，以及兼容的旧版数据区长度。
// 旧版 1732 字节帧没有 nFtState 字段，末尾 reserve 也少一个 double；
// 插件使用的关节位置/速度字段在两种帧中的偏移不变。
inline constexpr std::size_t kStateBodyBytes = 1744;
inline constexpr std::size_t kStateLegacyBodyBytes = 1732;
// 状态帧按 10 个轴存放数据，HY7 只使用前 7 个关节。
inline constexpr std::size_t kStateAxisCount = 10;
// 数据区从 0 开始按组计数：实际关节位置是第 5 组，实际关节速度是第 6 组。
inline constexpr std::size_t kStatePositionField = 5;
inline constexpr std::size_t kStateVelocityField = 6;
// 实际关节位置/速度在数据区中的字节偏移（分别为 400 和 480 字节）。
inline constexpr std::size_t kStatePositionOffset =
  kStatePositionField * kStateAxisCount * sizeof(double);
inline constexpr std::size_t kStateVelocityOffset =
  kStateVelocityField * kStateAxisCount * sizeof(double);
static_assert(kStatePositionOffset == 400);
static_assert(kStateVelocityOffset == 480);

// 8892 的 ServoJ 命令固定按 10 轴组织：7 个 HY7 关节后再补 3 个 0。
inline constexpr std::size_t kServoAxisCount = 10;
inline constexpr std::size_t kServoPaddingCount = kServoAxisCount - kJointCount;
// StartServo 的伺服增益。
inline constexpr double kServoGain = 8000.0;
// StartServo 的前瞻时间，单位秒。
inline constexpr double kServoLookahead = 0.05;
// StartServo 的伺服模式参数。
inline constexpr int kServoMode = 1;
// PushServoJ 关节角度的十进制小数位数。
inline constexpr int kServoCommandDecimals = 6;

// TCP 连接建立超时。
inline constexpr std::chrono::milliseconds kConnectTimeout {2000};
// 自封装 10003 文本命令的连接和单条应答超时。
inline constexpr std::chrono::milliseconds kRawIfTimeout {2000};
// 激活时等待 8893/8894 状态流就绪的总超时。
inline constexpr std::chrono::milliseconds kStateStartupTimeout {3000};
// 状态流启动期间的轮询间隔。
inline constexpr std::chrono::milliseconds kStateStartupPoll {5};
// 状态流启动前至少需要的有效帧数。
inline constexpr std::size_t kStateStartupFrames = 2;
// 状态读取线程 poll 的超时，也决定关闭线程的最长等待。
inline constexpr std::chrono::milliseconds kStatePollInterval {50};
// 最新状态帧超过该时间未更新即视为失效。
inline constexpr std::chrono::milliseconds kStateStaleTimeout {100};
// 8892 启动 ServoJ 后等待 FSM 25 的总超时。
inline constexpr std::chrono::milliseconds kServoStartTimeout {2000};
// 等待 FSM 25 期间持续发送保持命令和查询 FSM 的间隔。
inline constexpr std::chrono::milliseconds kServoStartPoll {10};
// 发送 StopServo 后、关闭 8892 前的等待时间。
inline constexpr std::chrono::milliseconds kServoStopSettle {20};

// 角度转弧度的换算系数。
inline constexpr double kDegToRad = 3.141592653589793 / 180.0;
// 指令范围在控制柜原始范围两端内缩的边距。当前保留为 0（不内缩），历史上曾设为 3°。
inline constexpr double kCommandLimitMargin = 0.0 * kDegToRad;
}  // namespace huayan_ros2_control::constants

namespace huayan_ros2_control
{
using JointArray = std::array<double, constants::kJointCount>;
}  // namespace huayan_ros2_control

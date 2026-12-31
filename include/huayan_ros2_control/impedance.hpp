#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "huayan_ros2_control/constants.hpp"
#include "huayan_ros2_control/raw_if_client.hpp"

namespace huayan_ros2_control
{
enum class ArmControlMode
{
  Position,
  JointImpedance,
  CartImpedance,
};

using CartesianArray = std::array<double, 6>;

const char * armControlModeName(ArmControlMode mode) noexcept;

// Settings read once from the <hardware> block. Indexing follows the cabinet arm ID
// (0 = left, 1 = right), not the controller joint order.
struct ArmControlConfig
{
  ArmControlMode mode = ArmControlMode::Position;
  int application = 0;
  std::array<JointArray, constants::kArmCount> joint_kp {};
  std::array<JointArray, constants::kArmCount> joint_kd {};
  std::array<CartesianArray, constants::kArmCount> cartesian_kp {};
  std::array<CartesianArray, constants::kArmCount> cartesian_kd {};
  std::array<JointArray, constants::kArmCount> nullspace_kp {};
  std::array<JointArray, constants::kArmCount> nullspace_kd {};
  bool nullspace_enabled = true;
};

// Parse arm_ctrl_mode / impedance_app / K/D parameters. arm_ctrl_mode values are
// case-insensitive: POSITION, JOINT_IMPEDANCE, CART_IMPEDANCE. Gains may contain one arm
// worth of values (broadcast to every controlled arm) or one block per controlled arm in
// left,right order. Missing values use the vendor example defaults.
bool parseArmControlConfig(
  const std::unordered_map<std::string, std::string> & hardware_parameters,
  const std::vector<unsigned> & arms, ArmControlConfig & config, std::string & error);

// Owns the extra 10003 IF connection and the force-control start/stop sequence. Only the
// new commands absent from the vendor SDK are sent here; normal position control stays on
// the SDK connection and high-speed ports.
class ImpedanceClient
{
public:
  bool start(
    const std::string & host, std::uint16_t port, const ArmControlConfig & config,
    const std::vector<unsigned> & arms,
    const std::array<JointArray, constants::kArmCount> & current_rad,
    std::string & error);
  bool stop(std::string & error);

private:
  bool stopStarted(std::string & error);

  RawIfClient raw_if_;
  std::array<bool, constants::kArmCount> started_ {};
};
}  // namespace huayan_ros2_control

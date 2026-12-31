#include "huayan_ros2_control/huayan_hardware.hpp"

#include <arpa/inet.h>
#include <chrono>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

namespace huayan_ros2_control
{
Callback HuayanHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != Callback::SUCCESS) {return Callback::ERROR;}
  try {
    commander_.logger_ = get_logger();
    commander_.clock_ = get_clock();
    const auto & p = info_.hardware_parameters;
    commander_.device_ip_ = p.at("device_ip");
    in_addr addr{};
    if (inet_pton(AF_INET, commander_.device_ip_.c_str(), &addr) != 1 || !addr.s_addr ||
      IN_MULTICAST(ntohl(addr.s_addr)) || addr.s_addr == INADDR_BROADCAST)
    {
      throw std::invalid_argument("explicit controller IPv4 required");
    }
    const auto & type = p.at("type");
    if (type == "dual") {
      commander_.arms_ = {0, 1};
    } else if (type == "left") {
      commander_.arms_ = {0};
    } else if (type == "right") {
      commander_.arms_ = {1};
    } else {
      throw std::invalid_argument("invalid topology");
    }
    std::string impedance_error;
    if (!parseArmControlConfig(
        p, commander_.arms_, commander_.arm_control_config_, impedance_error))
    {
      throw std::invalid_argument("impedance: " + impedance_error);
    }
    if (!info_.rw_rate) {throw std::invalid_argument("positive rw_rate required");}
    if (info_.joints.size() != 7 * commander_.arms_.size()) {
      throw std::invalid_argument("wrong joint count");
    }
    const size_t state_count = info_.joints.front().state_interfaces.size();
    if (state_count != 1 && state_count != 2) {
      throw std::invalid_argument("each joint must declare position and optionally velocity");
    }
    commander_.export_velocity_ = state_count == 2;
    commander_.joints_.clear();
    for (const auto & j : info_.joints) {
      size_t i = commander_.joints_.size();
      std::string prefix = commander_.arms_.size() == 1 ? "" : (i < 7 ? "left_" : "right_");
      if (j.name != prefix + "joint" + std::to_string(i % 7 + 1) ||
        j.command_interfaces.size() != 1 ||
        j.command_interfaces[0].name != "position" ||
        j.state_interfaces.size() != state_count ||
        j.state_interfaces[0].name != "position" ||
        (commander_.export_velocity_ && j.state_interfaces[1].name != "velocity")) {
        throw std::invalid_argument(j.name);
      }
      commander_.joints_.push_back({j.name + "/position", j.name + "/velocity", 0, 0});
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "HY7 configuration rejected: %s", ex.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

Callback HuayanHardware::on_configure(const State &)
{
  for (auto & j : commander_.joints_) {
    j.position_handle = get_state_interface_handle(j.pos);
    if (commander_.export_velocity_) {
      j.velocity_handle = get_state_interface_handle(j.vel);
    }
    j.command_handle = get_command_interface_handle(j.pos);
  }
  if (!commander_.open()) {commander_.reportError(0); return Callback::ERROR;}
  commander_.fault_ = false;
  if (!commander_.prepareController()) {commander_.closeSession(); return Callback::ERROR;}
  for (unsigned id = 0; id < 2; ++id) {
    if (!commander_.checkModel(id)) {
      commander_.reportError(id);
      commander_.closeSession();
      return Callback::ERROR;
    }
  }
  if (!commander_.loadJointLimits()) {commander_.closeSession(); return Callback::ERROR;}
  if (!commander_.snapshot()) {commander_.closeSession(); return Callback::ERROR;}
  return Callback::SUCCESS;
}

Callback HuayanHardware::on_activate(const State &)
{
  if (commander_.active_ || commander_.fault_ || !commander_.connected_) {
    return Callback::ERROR;
  }
  if (!rclcpp::ok()) {return Callback::ERROR;}
  if (!commander_.checkStartupPose()) {return Callback::ERROR;}
  if (!rclcpp::ok()) {return Callback::ERROR;}
  if (!commander_.enableOnce()) {
    commander_.reportError(0);
    commander_.finishSession();
    return Callback::ERROR;
  }
  int fsm = -1;
  if (!commander_.waitForFsm(static_cast<int>(Fsm::Standby), std::chrono::seconds(30), fsm)) {
    if (commander_.error_ != 0) {
      commander_.reportError(0);
    } else {
      RCLCPP_ERROR(get_logger(),
        "HY7 GrpEnable did not reach Standby(%d) within 30 s; current FSM=%d "
        "(shared by both arms; check alarms, E-stop, safety IO and teach mode)",
        static_cast<int>(Fsm::Standby), fsm);
    }
    commander_.finishSession();
    return Callback::ERROR;
  }
  if (!commander_.openHighSpeed()) {
    commander_.finishSession();
    return Callback::ERROR;
  }
  if (!commander_.snapshot() || !rclcpp::ok()) {
    commander_.fault_ = true;
    commander_.finishSession();
    return Callback::ERROR;
  }
  Hy7Commander::Targets targets {};
  if (!commander_.collectTargets(targets, true)) {
    commander_.fault_ = true;
    commander_.finishSession();
    return Callback::ERROR;
  }
  if (!commander_.startImpedance()) {
    commander_.fault_ = true;
    commander_.finishSession();
    return Callback::ERROR;
  }
  for (size_t i = 0; i < commander_.arms_.size(); ++i) {
    const auto id = commander_.arms_[i];
    commander_.started_[id] = true;
    if (!commander_.startServo(id) || !commander_.servoJ(id, targets[i])) {
      commander_.reportError(id);
      commander_.fault_ = true;
      commander_.finishSession();
      return Callback::ERROR;
    }
  }
  if (!commander_.waitForServoStart()) {
    commander_.reportError(0);
    commander_.fault_ = true;
    commander_.finishSession();
    return Callback::ERROR;
  }
  bool ok = commander_.snapshot() && rclcpp::ok();
  if (ok) {
    for (auto & j : commander_.joints_) {
      if (!set_command(j.command_handle, j.q, false)) {ok = false; break;}
    }
  }
  if (ok) {ok = commander_.push(true);}
  if (!ok) {
    commander_.fault_ = true;
    commander_.finishSession();
    return Callback::ERROR;
  }
  commander_.active_ = true;
  return Callback::SUCCESS;
}

Result HuayanHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (commander_.fault_) {return Result::ERROR;}
  std::lock_guard lock(commander_.primary_mutex_);
  if (commander_.snapshot()) {return Result::OK;}
  return commander_.fail("invalid feedback");
}

Result HuayanHardware::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (commander_.fault_) {return Result::ERROR;}
  if (!commander_.active_) {return Result::OK;}
  std::lock_guard lock(commander_.primary_mutex_);
  if (commander_.fault_) {return Result::ERROR;}
  if (period.nanoseconds() <= 0) {
    return commander_.fail("non-positive controller period");
  }
  if (!commander_.push(false)) {
    return commander_.fail("position write rejected");
  }
  return Result::OK;
}

Callback HuayanHardware::on_deactivate(const State &)
{
  return commander_.finishSession() ? Callback::SUCCESS : Callback::ERROR;
}

Callback HuayanHardware::on_cleanup(const State &)
{
  return commander_.closeSession() ? Callback::SUCCESS : Callback::ERROR;
}

Callback HuayanHardware::on_shutdown(const State &)
{
  return commander_.closeSession() ? Callback::SUCCESS : Callback::ERROR;
}

Callback HuayanHardware::on_error(const State &)
{
  return commander_.closeSession() ? Callback::SUCCESS : Callback::ERROR;
}
}  // namespace huayan_ros2_control
PLUGINLIB_EXPORT_CLASS(huayan_ros2_control::HuayanHardware, hardware_interface::SystemInterface)

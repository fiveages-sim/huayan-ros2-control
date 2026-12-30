#pragma once

#include "hardware_interface/system_interface.hpp"
#include "huayan_ros2_control/command.h"

namespace huayan_ros2_control
{
using Callback = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
using State = rclcpp_lifecycle::State;

class HuayanHardware final : public hardware_interface::SystemInterface
{
public:
  Callback on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  Callback on_configure(const State &) override;
  Callback on_activate(const State &) override;
  Callback on_deactivate(const State &) override;
  Callback on_cleanup(const State &) override;
  Callback on_shutdown(const State &) override;
  Callback on_error(const State &) override;
  Result read(const rclcpp::Time &, const rclcpp::Duration &) override;
  Result write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  HY7CommanderRos2 commander_;
};
}  // namespace huayan_ros2_control

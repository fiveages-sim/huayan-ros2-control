#pragma once
#include <atomic>
#include <chrono>
#include <mutex>
#include <vector>
#include "hardware_interface/system_interface.hpp"
#include "huayan_ros2_control/command.h"

namespace huayan_ros2_control
{
  using Callback = hardware_interface::CallbackReturn;
  using Result = hardware_interface::return_type;
  using State = rclcpp_lifecycle::State;
  using Clock = std::chrono::steady_clock;

  class HuayanHardware final: public hardware_interface::SystemInterface
  {
public:
    ~HuayanHardware() override;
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
    struct Joint
    {
      std::string pos, vel;
      double lower = 0, upper = 0;  // Controller-reported range, used for startup checks.
      double command_lower = 0, command_upper = 0;  // 95% of the range centered on its midpoint.
      hardware_interface::StateInterface::SharedPtr position_handle {}, velocity_handle {};
      hardware_interface::CommandInterface::SharedPtr command_handle {};
      double q = 0;
    };
    enum class StopResult {Accepted, SecondStateRejection, Failed};
    bool second_stop_pending_ = false;
    StopResult stop();
    StopResult requestStops();
    bool finishSession();
    bool closeSession();
    bool loadJointLimits();
    bool checkStartupPose() const;
    using Feedback = std::array<ArmFeedback, 2>;  // Indexed by cabinet arm ID.
    using Targets = std::array<JointArray, 2>;   // Indexed by configured arm order.
    bool publishFeedback();
    bool snapshot();
    bool collectTargets(Targets & target, bool first);
    bool dispatch(const Targets & target, Clock::time_point sampled_at, bool first);
    bool push(bool first);
    bool reportError(unsigned id);
    Result fail(const char * why);

    HY7CommanderRos2 commander_;
    std::vector < Joint > joints_;
    std::vector < unsigned > arms_;
    Feedback feedback_ {};
    std::mutex primary_mutex_;
    std::atomic<bool> fault_ {false};
    std::array < bool, 2 > started_ {};
    std::string device_ip_;
    std::atomic<bool> active_ {false};
    bool export_velocity_ = true;
    std::chrono::duration<double> cycle_ {}, max_gap_ {};
    Clock::time_point stamp_ {}, last_push_ {}, read_end_ {};
    std::array<Clock::duration, 2> servo_elapsed_ {};
    unsigned pushed_mask_ = 0;
  };
}  // namespace huayan_ros2_control

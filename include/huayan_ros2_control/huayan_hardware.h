#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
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
      double lower, upper;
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
    bool selectedArm(unsigned id) const;
    bool checkLimits();
    bool checkStartupPose() const;
    using Feedback = std::array<ArmFeedback, 2>;  // Indexed by cabinet arm ID.
    using Targets = std::array<JointArray, 2>;   // Indexed by configured arm order.
    bool readMeasured();
    bool publishFeedback();
    bool snapshot(bool starting = false, bool servo_started = false);
    bool collectTargets(Targets & target, bool first);
    bool dispatch(const Targets & target, Clock::time_point sampled_at, bool first);
    bool startGuard();
    void guardLoop();
    bool guardFresh() const;
    bool checkGuard();
    void guardFault();
    void joinGuard();
    bool push(bool first);
    bool reportError(unsigned id);
    Result fail(const char * why);

    HY7CommanderRos2 commander_;
    std::vector < Joint > joints_;
    std::vector < unsigned > arms_;
    std::vector < unsigned > monitor_arms_;
    Feedback feedback_ {};
    // BoxID 0 belongs to the controller. Only a latched guard failure
    // may take this lock from another thread to request GrpStop.
    std::mutex primary_mutex_;
    struct Guard
    {
      HY7FeedbackSession session{HY7FeedbackSession::Channel::Secondary};
      std::thread thread;
      std::mutex mutex;
      std::condition_variable wake;
      bool closing = false;
      Clock::duration period{};
      std::atomic<Clock::time_point> sampled_at{Clock::time_point{}};
    } guard_;
    std::atomic<bool> fault_ {false};
    bool guarded_ = true, have_measurement_ = false;
    std::array < bool, 2 > started_ {};
    std::string host_;
    std::atomic<bool> active_ {false};
    bool control_ = false;
    bool auto_enable_ = false;
    bool export_velocity_ = true;
    MotionLimits limits_ {};
    std::chrono::duration<double> cycle_ {}, max_gap_ {};
    Clock::time_point stamp_ {}, last_push_ {}, read_end_ {};
    std::array<Clock::duration, 2> servo_elapsed_ {};
    unsigned pushed_mask_ = 0;
  };
}  // namespace huayan_ros2_control

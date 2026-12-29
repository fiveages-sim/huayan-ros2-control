#include "huayan_ros2_control/huayan_hardware.h"

namespace huayan_ros2_control
{
bool HuayanHardware::startGuard()
{
  // Seed the guard with the complete post-StartServo snapshot. Never
  // refresh its timestamp simply because a new controller tick arrived.
  guard_.sampled_at.store(stamp_);
  guard_.closing = false;
  have_measurement_ = false;
  if (!guardFresh()) {
    RCLCPP_ERROR(get_logger(), "HY7 startup status expired before guard start");
    return false;
  }
  try {
    guard_.thread = std::thread(&HuayanHardware::guardLoop, this);
  } catch (const std::system_error & e) {
    RCLCPP_ERROR(get_logger(), "Cannot start HY7 guard: %s", e.what());
    return false;
  }
  const double seconds = std::chrono::duration<double>(guard_.period).count();
  RCLCPP_INFO(get_logger(),
    "HY7 direct joint I/O %.1f Hz, status guard %.1f Hz, status deadline %.1f ms",
    1.0 / cycle_.count(), 1.0 / seconds, 2000 * seconds);
  return true;
}

void HuayanHardware::joinGuard()
{
  if (!guard_.thread.joinable()) {return;}
  {
    std::lock_guard lock(guard_.mutex);
    guard_.closing = true;
  }
  guard_.wake.notify_one();
  guard_.thread.join();
}

bool HuayanHardware::guardFresh() const
{
  const auto sampled = guard_.sampled_at.load();
  return !fault_ && Clock::now() - sampled <= 2 * guard_.period;
}

void HuayanHardware::guardFault()
{
  // Inhibit the next push before logging or waiting for an in-flight SDK call.
  // The guard never takes the primary lock for normal polling.
  if (!fault_.exchange(true)) {
    std::lock_guard lock(primary_mutex_);
    requestStops();
  }
}

bool HuayanHardware::checkGuard()
{
  for (auto id : monitor_arms_) {
    if (fault_) {return false;}
    ArmFeedback status{};
    if (!guard_.session.readStatus(id, status)) {
      guardFault();
      RCLCPP_ERROR(get_logger(), "HY7 guard arm=%u %s rc=%d", id,
        guard_.session.operation(), guard_.session.error());
      return false;
    }
    // Feedback-only sessions can observe a disabled cabinet.
    if (control_ && active_.load()) {
      const bool selected = selectedArm(id);
      const bool invalid = selected ?
        (!status.ready || status.fsm != 25) :
        (!status.ready || (status.fsm != 33 && status.fsm != 25) ||
        (status.fsm == 33 && status.moving));
      if (invalid) {
        guardFault();
        RCLCPP_ERROR(get_logger(), "HY7 guard arm=%u unsafe state fsm=%d ready=%d",
          id, status.fsm, status.ready);
        return false;
      }
    }
  }
  return true;
}

void HuayanHardware::guardLoop()
{
  try {
    for (;;) {
      const auto begin = Clock::now();
      if (!checkGuard()) {return;}
      const auto end = Clock::now();
      if (!guardFresh() || end - begin > 2 * guard_.period) {
        if (fault_) {return;}
        guardFault();
        RCLCPP_ERROR(get_logger(), "HY7 guard status expired");
        return;
      }
      // Only a complete pass refreshes the heartbeat, dated from the oldest query.
      guard_.sampled_at.store(begin);
      std::unique_lock lock(guard_.mutex);
      if (guard_.wake.wait_until(lock, begin + guard_.period, [this] {
          return guard_.closing || fault_.load();
        })) {return;}
    }
  } catch (const std::exception & e) {
    guardFault();
    RCLCPP_ERROR(get_logger(), "HY7 guard failed: %s", e.what());
  }
}
}  // namespace huayan_ros2_control

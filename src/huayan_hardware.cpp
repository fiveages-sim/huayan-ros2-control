#include "huayan_ros2_control/huayan_hardware.h"
#include <arpa/inet.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <pluginlib/class_list_macros.hpp>

namespace huayan_ros2_control
{
using namespace std::chrono_literals;

namespace
{
// Limit commands to 95% of the controller-reported range, centered on the range midpoint.
// Feedback and startup pose checks still use the original controller-reported range.
constexpr double kCommandLimitScale = 0.95;
}

HuayanHardware::~HuayanHardware()
{
  closeSession();
}

bool HuayanHardware::reportError(unsigned id)
{
  RCLCPP_ERROR(get_logger(), "HY7 arm=%u %s rc=%d", id, commander_.operation(), commander_.error());
  return false;
}

HuayanHardware::StopResult HuayanHardware::stop()
{
  active_ = false;
  StopResult result;
  {
    std::lock_guard lock(primary_mutex_);
    result = requestStops();
  }
  return result;
}

HuayanHardware::StopResult HuayanHardware::requestStops()
{
  // A write/read fault may already have issued both stops before lifecycle cleanup.
  if (second_stop_pending_) {return StopResult::SecondStateRejection;}
  constexpr int command_prohibited_in_state = 40102;
  auto result = StopResult::Accepted;
  bool left_accepted = false;
  for (auto id : arms_) {
    if (!started_[id]) {continue;}
    const int rc = commander_.stop(id);
    RCLCPP_INFO(get_logger(), "arm=%u GrpStop rc=%d", id, rc);
    started_[id] = rc != 0;
    if (id == 0 && rc == 0) {left_accepted = true;}
    if (rc == 0) {continue;}
    // A state rejection does not establish that either arm has stopped.
    result = id == 1 && left_accepted && rc == command_prohibited_in_state &&
      commander_.ownsEnable() ? StopResult::SecondStateRejection : StopResult::Failed;
  }
  second_stop_pending_ = result == StopResult::SecondStateRejection;
  if (result == StopResult::Failed) {fault_ = true;}
  return result;
}

// Only lifecycle callbacks wait for the controller to reach standby and disable.
bool HuayanHardware::finishSession()
{
  const auto result = stop();
  if (!commander_.ownsEnable()) {
    return result == StopResult::Accepted && !commander_.disableFailed();
  }
  const bool verified = commander_.finishEnable();
  if (!verified) {
    fault_ = true;
    RCLCPP_ERROR(get_logger(), "HY7 GrpDisable failed. Check both arms on site.");
    return reportError(0);
  }
  second_stop_pending_ = false;
  started_ = {};
  RCLCPP_INFO(get_logger(), "HY7 GrpDisable completed");
  if (result == StopResult::SecondStateRejection) {
    RCLCPP_WARN(get_logger(),
      "Right GrpStop rejected (40102) after left stop accepted.");
  }
  return result != StopResult::Failed;
}

bool HuayanHardware::closeSession()
{
  bool ok = finishSession();
  if (!commander_.disconnect()) {return reportError(0);}
  started_ = {};
  return ok;
}

Result HuayanHardware::fail(const char * why)
{
  // Called on the controller thread with primary_mutex_ held. Do not
  // wait for a blocked status transaction before issuing the stop.
  if (!fault_.exchange(true)) {requestStops();}
  RCLCPP_ERROR(get_logger(), "HY7 stopped command output: %s", why);
  return Result::ERROR;
}

bool HuayanHardware::loadJointLimits()
{
  for (size_t i = 0; i < arms_.size(); ++i) {
    JointArray lower{}, upper{};
    if (!commander_.readJointRange(arms_[i], lower, upper)) {return reportError(arms_[i]);}
    for (size_t k = 0; k < 7; ++k) {
      auto & j = joints_[i * 7 + k];
      j.lower = lower[k];
      j.upper = upper[k];
      const double center = (lower[k] + upper[k]) * 0.5;
      const double half_span = (upper[k] - lower[k]) * 0.5;
      j.command_lower = center - half_span * kCommandLimitScale;
      j.command_upper = center + half_span * kCommandLimitScale;
    }
  }
  return true;
}

bool HuayanHardware::checkStartupPose() const
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    const auto & j = joints_[i];
    const double q = feedback_[arms_[i / 7]].position[i % 7];
    if (q < j.lower || q > j.upper) {
      RCLCPP_ERROR(get_logger(), "%s cannot synchronize position %g outside [%g, %g]",
        j.pos.c_str(), q, j.lower, j.upper);
      return false;
    }
  }
  return true;
}

bool HuayanHardware::snapshot()
{
  if (!commander_.isConnected() || fault_) {return false;}
  stamp_ = Clock::now();
  for (auto id : arms_) {
    if (!commander_.readJoints(id, feedback_[id], export_velocity_)) {return reportError(id);}
  }
  return publishFeedback();
}

bool HuayanHardware::publishFeedback()
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    auto & j = joints_[i];
    j.q = feedback_[arms_[i / 7]].position[i % 7];
    if (!set_state(j.position_handle, j.q, false) ||
      (export_velocity_ && !set_state(j.velocity_handle, feedback_[arms_[i / 7]].velocity[i % 7], false))) {return false;}
  }
  return true;
}

bool HuayanHardware::push(bool first)
{
  Targets target{};
  if (!collectTargets(target, first)) {
    servo_elapsed_ = {};
    pushed_mask_ = 0;
    return false;
  }
  return dispatch(target, stamp_, first);
}

bool HuayanHardware::collectTargets(Targets & target, bool first)
{
  // ros2_control limits trajectory steps. Validate the entire outgoing pair before dispatch.
  for (size_t n = 0; n < joints_.size(); ++n) {
    auto & j = joints_[n];
    auto & q = target[n / 7][n % 7];
    if (first) {q = j.q;} else if (!get_command(j.command_handle, q, false)) {return false;}
    if (!std::isfinite(q)) {
      RCLCPP_ERROR(get_logger(), "%s rejected non-finite command", j.pos.c_str());
      return false;
    }
    if (q < j.command_lower || q > j.command_upper) {
      const double clipped = std::clamp(q, j.command_lower, j.command_upper);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "%s clipped command %g to %g within scaled command range [%g, %g]",
        j.pos.c_str(), q, clipped, j.command_lower, j.command_upper);
      q = clipped;
    }
  }
  return true;
}

bool HuayanHardware::dispatch(const Targets & target, Clock::time_point sampled_at, bool first)
{
  servo_elapsed_ = {};
  pushed_mask_ = 0;
  // Collect timing during dispatch. Log only after all selected arms have returned.
  const auto begin = Clock::now();
  auto sent = begin;
  for (size_t i = 0; i < arms_.size(); ++i) {
    auto id = arms_[i];
    if (fault_) {return false;}
    sent = Clock::now();
    const bool accepted = commander_.servoJ(id, target[i]);
    servo_elapsed_[id] = Clock::now() - sent;
    if (!accepted) {return reportError(id);}
    pushed_mask_ |= 1u << id;
  }
  const auto age = Clock::now() - sampled_at;
  const auto gap = first ? Clock::duration::zero() : sent - last_push_;
  using Ms = std::chrono::duration<double, std::milli>;
  if (age > max_gap_ || gap > max_gap_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "HY7 ServoJ succeeded beyond two cycles: feedback_age=%.3f ms push_gap=%.3f ms "
      "servo_L=%.3f ms servo_R=%.3f ms accepted_mask=%u",
      Ms(age).count(), Ms(gap).count(), Ms(servo_elapsed_[0]).count(),
      Ms(servo_elapsed_[1]).count(), pushed_mask_);
  } else if (age > cycle_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "HY7 ServoJ succeeded late (feedback age %.3f ms)", Ms(age).count());
  }
  last_push_ = begin;
  return !fault_;
}

Callback HuayanHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != Callback::SUCCESS) {return Callback::ERROR;}
  try {
    const auto & p = info_.hardware_parameters;
    device_ip_ = p.at("device_ip");
    in_addr addr{};
    if (inet_pton(AF_INET, device_ip_.c_str(), &addr) != 1 || !addr.s_addr ||
      IN_MULTICAST(ntohl(addr.s_addr)) || addr.s_addr == INADDR_BROADCAST)
    {
      throw std::invalid_argument("explicit controller IPv4 required");
    }
    const auto & type = p.at("type");
    if (type == "dual") {
      arms_ = {0, 1};
    } else if (type == "left") {
      arms_ = {0};
    } else if (type == "right") {
      arms_ = {1};
    } else {
      throw std::invalid_argument("invalid topology");
    }
    if (!info_.rw_rate) {throw std::invalid_argument("positive rw_rate required");}
    cycle_ = std::chrono::duration<double>(1.0 / info_.rw_rate);
    max_gap_ = 2 * cycle_;
    if (info_.joints.size() != 7 * arms_.size()) {throw std::invalid_argument("wrong joint count");}
    const size_t state_count = info_.joints.front().state_interfaces.size();
    if (state_count != 1 && state_count != 2) {
      throw std::invalid_argument("each joint must declare position and optionally velocity");
    }
    export_velocity_ = state_count == 2;
    for (const auto & j : info_.joints) {
      size_t i = joints_.size();
      std::string prefix = arms_.size() == 1 ? "" : (i < 7 ? "left_" : "right_");
      if (j.name != prefix + "joint" + std::to_string(i % 7 + 1) ||
        j.command_interfaces.size() != 1 ||
        j.command_interfaces[0].name != "position" ||
        j.state_interfaces.size() != state_count ||
        j.state_interfaces[0].name != "position" ||
        (export_velocity_ && j.state_interfaces[1].name != "velocity")) {throw std::invalid_argument(j.name);}
      Joint axis{j.name + "/position", j.name + "/velocity", 0, 0};
      joints_.push_back(axis);
    }
  } catch(const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "HY7 configuration rejected: %s", ex.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

Callback HuayanHardware::on_configure(const State &)
{
  for (auto & j : joints_) {
    j.position_handle = get_state_interface_handle(j.pos);
    if (export_velocity_) {j.velocity_handle = get_state_interface_handle(j.vel);}
    j.command_handle = get_command_interface_handle(j.pos);
  }
  if (!commander_.init(device_ip_)) {reportError(0); return Callback::ERROR;}
  fault_ = false;
  // Enable is shared by both arms, including in single-arm mode.
  for (unsigned id = 0; id < 2; ++id) {
    if (!commander_.checkModel(id)) {
      reportError(id);
      closeSession();
      return Callback::ERROR;
    }
  }
  if (!loadJointLimits()) {closeSession(); return Callback::ERROR;}
  if (!snapshot()) {closeSession(); return Callback::ERROR;}
  return Callback::SUCCESS;
}

Callback HuayanHardware::on_activate(const State &)
{
  if (active_ || fault_ || !commander_.isConnected()) {
    return Callback::ERROR;
  }
  if (!rclcpp::ok()) {return Callback::ERROR;}
  if (!checkStartupPose()) {return Callback::ERROR;}
  if (!rclcpp::ok()) {return Callback::ERROR;}
  if (!commander_.enableOnce()) {
    reportError(0);
    finishSession();
    return Callback::ERROR;
  }
  RCLCPP_INFO(get_logger(), "HY7 GrpEnable completed");
  if (!snapshot() || !rclcpp::ok()) {
    finishSession();
    return Callback::ERROR;
  }
  const auto begin = Clock::now();
  for (auto id : arms_) {
    started_[id] = true;
    if (!commander_.startServo(id, cycle_.count())) {
      reportError(id);
      fault_ = true;
      finishSession();
      return Callback::ERROR;
    }
  }
  std::this_thread::sleep_for(10ms);
  const auto started = Clock::now();
  // StartServo can outlast the preflight sample. Never re-date an old measurement.
  bool ok = snapshot() && rclcpp::ok();
  const auto refreshed = Clock::now();
  if (ok) {
    for (auto & j : joints_) {
      if (!set_command(j.command_handle, j.q, false)) {ok = false; break;}
    }
  }
  const bool attempted = ok;
  if (ok) {ok = push(true);}
  const auto end = Clock::now();
  if (!ok) {fault_ = true; finishSession();}
  using Ms = std::chrono::duration<double, std::milli>;
  RCLCPP_INFO(get_logger(), "HY7 sync ok=%d refreshed=%d start_ms=%.3f refresh_ms=%.3f push_phase_ms=%.3f",
    ok, attempted, Ms(started - begin).count(), Ms(refreshed - started).count(), Ms(end - refreshed).count());
  if (!ok) {return Callback::ERROR;}
  active_ = true;
  return Callback::SUCCESS;
}

Result HuayanHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (fault_) {return Result::ERROR;}
  std::lock_guard lock(primary_mutex_);
  const auto begin = Clock::now();
  const bool ok = snapshot();
  read_end_ = Clock::now();
  if (ok) {return Result::OK;}
  const auto result = fail("invalid feedback");
  RCLCPP_ERROR(get_logger(), "Read elapsed=%.3f ms",
    std::chrono::duration<double, std::milli>(read_end_ - begin).count());
  return result;
}
Result HuayanHardware::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (fault_) {return Result::ERROR;}
  if (!active_) {return Result::OK;}
  std::lock_guard lock(primary_mutex_);
  if (fault_) {return Result::ERROR;}
  if (period.nanoseconds() <= 0) {
    return fail("non-positive controller period");
  }
  if (std::chrono::nanoseconds(period.nanoseconds()) > max_gap_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "HY7 controller period %.3f ms exceeded two cycles (%.3f ms)",
      period.seconds() * 1000.0, max_gap_.count() * 1000.0);
  }
  const auto write_begin = Clock::now();
  if (!push(false)) {
    const auto now = Clock::now();
    const auto age = std::chrono::duration<double, std::milli>(now - stamp_).count();
    const auto gap = std::chrono::duration<double, std::milli>(now - last_push_).count();
    const auto result = fail("position write rejected");
    RCLCPP_ERROR(get_logger(), "At rejection: period=%.3f ms feedback_age=%.3f ms push_gap=%.3f ms",
                 period.seconds() * 1000.0, age, gap);
    // Only report after requesting stop. Mask bits denote successful SDK calls.
    using Ms = std::chrono::duration<double, std::milli>;
    if (read_end_ >= stamp_) {
      RCLCPP_ERROR(get_logger(),
        "Cycle ms: read=%.3f read_to_write=%.3f write=%.3f servo_L=%.3f servo_R=%.3f accepted_mask=%u",
        Ms(read_end_ - stamp_).count(), Ms(write_begin - read_end_).count(),
        Ms(now - write_begin).count(), Ms(servo_elapsed_[0]).count(),
        Ms(servo_elapsed_[1]).count(), pushed_mask_);
    }
    return result;
  }
  return Result::OK;
}
Callback HuayanHardware::on_deactivate(const State &)
{
  return finishSession() ? Callback::SUCCESS : Callback::ERROR;
}
Callback HuayanHardware::on_cleanup(const State &)
{
  return closeSession() ? Callback::SUCCESS : Callback::ERROR;
}
Callback HuayanHardware::on_error(const State &) {return on_cleanup(State{});}
Callback HuayanHardware::on_shutdown(const State &) {return on_cleanup(State{});}

}  // namespace huayan_ros2_control
PLUGINLIB_EXPORT_CLASS(huayan_ros2_control::HuayanHardware, hardware_interface::SystemInterface)

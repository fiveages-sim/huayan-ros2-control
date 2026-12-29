#include "huayan_ros2_control/huayan_hardware.h"
#include <arpa/inet.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <pluginlib/class_list_macros.hpp>

namespace huayan_ros2_control
{
using namespace std::chrono_literals;

HuayanHardware::~HuayanHardware()
{
  closeSession();
}

bool HuayanHardware::reportError(unsigned id)
{
  RCLCPP_ERROR(get_logger(), "HY7 arm=%u %s rc=%d", id, commander_.operation(), commander_.error());
  return false;
}

bool HuayanHardware::selectedArm(unsigned id) const
{
  return std::find(arms_.begin(), arms_.end(), id) != arms_.end();
}

HuayanHardware::StopResult HuayanHardware::stop()
{
  active_ = false;
  have_measurement_ = false;
  StopResult result;
  {
    std::lock_guard lock(primary_mutex_);
    result = requestStops();
  }
  joinGuard();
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
    RCLCPP_ERROR(get_logger(), "HY7 disable not confirmed. Check both arms on site.");
    return reportError(0);
  }
  second_stop_pending_ = false;
  started_ = {};
  RCLCPP_INFO(get_logger(), "HY7 both arms disabled and stationary (FSM 24)");
  if (result == StopResult::SecondStateRejection) {
    RCLCPP_WARN(get_logger(),
      "Right GrpStop rejected (40102) after left stop accepted. Both arms verified off.");
  }
  return result != StopResult::Failed;
}

bool HuayanHardware::closeSession()
{
  bool ok = finishSession();
  if (!guard_.session.disconnect()) {
    RCLCPP_ERROR(get_logger(), "HY7 BoxID 1 disconnect rc=%d", guard_.session.error());
    ok = false;
  }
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

bool HuayanHardware::checkLimits()
{
  for (size_t i = 0; i < arms_.size(); ++i) {
    JointArray lower{}, upper{};
    for (size_t k = 0; k < 7; ++k) {
      lower[k] = joints_[i * 7 + k].lower;
      upper[k] = joints_[i * 7 + k].upper;
    }
    if (!commander_.checkLimits(arms_[i], lower, upper, limits_)) {return reportError(arms_[i]);}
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

// Full synchronous checks for lifecycle transitions and the single-session fallback.
bool HuayanHardware::snapshot(bool starting, bool servo_started)
{
  if (!commander_.isConnected() || fault_) {return false;}
  stamp_ = Clock::now();
  const bool active = active_.load();
  for (auto id : monitor_arms_) {
    auto & fb = feedback_[id];
    const bool selected = selectedArm(id);
    const bool ok = selected ?
      commander_.getCurrentJointStatus(id, fb, !active || export_velocity_) :
      commander_.readStatus(id, fb);
    if (!ok) {return reportError(id);}
    if (control_ && (active || starting)) {
      if (!fb.ready) {
        RCLCPP_ERROR(get_logger(), "arm=%u unsafe state fsm=%d moving=%d ready=%d",
          id, fb.fsm, fb.moving, fb.ready);
        return false;
      }
      if (servo_started || active) {
        if (selected) {
          if (fb.fsm != 25) {
            RCLCPP_ERROR(get_logger(), "arm=%u expected Moving(25), got fsm=%d", id, fb.fsm);
            return false;
          }
        } else if ((fb.fsm != 33 && fb.fsm != 25) || (fb.fsm == 33 && fb.moving)) {
          RCLCPP_ERROR(get_logger(), "arm=%u unexpected monitored state fsm=%d moving=%d",
            id, fb.fsm, fb.moving);
          return false;
        }
      } else if (fb.fsm != 33 || fb.moving) {
        RCLCPP_ERROR(get_logger(), "arm=%u expected stationary Standby(33), got fsm=%d moving=%d",
          id, fb.fsm, fb.moving);
        return false;
      }
    }
  }
  if (control_ && starting && !checkStartupPose()) {return false;}
  return publishFeedback();
}

bool HuayanHardware::readMeasured()
{
  have_measurement_ = false;
  stamp_ = Clock::now();
  if (!guardFresh()) {return false;}
  for (auto id : arms_) {
    if (fault_) {return false;}
    if (!commander_.readJoints(id, feedback_[id], export_velocity_)) {return reportError(id);}
  }
  // Publish only a complete, current set. No position cache or target queue.
  if (!guardFresh() || Clock::now() - stamp_ > max_gap_ || !publishFeedback()) {return false;}
  have_measurement_ = true;
  return true;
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
    if (!std::isfinite(q) || q < j.lower || q > j.upper) {
      RCLCPP_ERROR(get_logger(), "%s rejected command %g outside [%g, %g]",
        j.pos.c_str(), q, j.lower, j.upper);
      return false;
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
    if (guarded_ && !first && (!guardFresh() || Clock::now() - sampled_at > max_gap_)) {
      RCLCPP_ERROR(get_logger(), "HY7 expired guard or joint sample before arm=%u ServoJ", id);
      return false;
    }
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
    host_ = p.at("host");
    in_addr addr{};
    if (inet_pton(AF_INET, host_.c_str(), &addr) != 1 || !addr.s_addr ||
      IN_MULTICAST(ntohl(addr.s_addr)) || addr.s_addr == INADDR_BROADCAST)
    {
      throw std::invalid_argument("explicit controller IPv4 required");
    }
    const auto & side = p.at("side");
    if (side == "dual") {
      arms_ = {0, 1};
    } else if (side == "left") {
      arms_ = {0};
    } else if (side == "right") {
      arms_ = {1};
    } else {
      throw std::invalid_argument("invalid topology");
    }
    control_ = p.at("mode") == "position";
    if (!control_ && p.at("mode") != "feedback") {throw std::invalid_argument("invalid mode");}
    // Keep async_io=false as a one-session diagnostic fallback.
    if (auto it = p.find("async_io"); it != p.end()) {
      if (it->second != "true" && it->second != "false") {
        throw std::invalid_argument("async_io must be true or false");
      }
      guarded_ = it->second == "true";
    }
    if (control_ || guarded_) {
      if (!info_.rw_rate) {throw std::invalid_argument("positive rw_rate required");}
      cycle_ = std::chrono::duration<double>(1.0 / info_.rw_rate);
      max_gap_ = 2 * cycle_;
    }
    if (guarded_) {
      unsigned long rate = 50;
      if (auto it = p.find("guard_rate"); it != p.end()) {
        const auto & value = it->second;
        if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos) {
          throw std::invalid_argument("invalid guard_rate");
        }
        rate = std::stoul(value);
      }
      if (!rate) {throw std::invalid_argument("positive guard_rate required");}
      guard_.period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / rate));
      if (guard_.period <= Clock::duration::zero()) {throw std::invalid_argument("invalid guard_rate");}
    }
    if (control_) {
      const auto & enable = p.at("auto_enable");
      if (enable != "true" && enable != "false") {
        throw std::invalid_argument("auto_enable must be true or false");
      }
      auto_enable_ = enable == "true";
      auto positive = [&](const char * key) {
          size_t len = 0;
          double v = std::stod(p.at(key), &len);
          if (len != p.at(key).size() || !std::isfinite(v) || v <= 0) {
            throw std::invalid_argument(key);
          }
          return v;
        };
      limits_ = {positive("max_velocity"), positive("max_acceleration"), positive("max_jerk")};
    }
    monitor_arms_ = arms_;
    if (control_ && auto_enable_) {monitor_arms_ = {0u, 1u};}
    if (info_.joints.size() != 7 * arms_.size()) {throw std::invalid_argument("wrong joint count");}
    export_velocity_ = !(control_ && arms_.size() == 2 &&
      info_.joints.front().state_interfaces.size() == 1);
    for (const auto & j : info_.joints) {
      size_t i = joints_.size();
      std::string prefix = arms_.size() == 1 ? "" : (i < 7 ? "left_" : "right_");
      if (j.name != prefix + "joint" + std::to_string(i % 7 + 1) ||
        j.command_interfaces.size() != size_t(control_) ||
        (control_ && j.command_interfaces[0].name != "position") ||
        j.state_interfaces.size() != (export_velocity_ ? 2u : 1u) ||
        j.state_interfaces[0].name != "position" ||
        (export_velocity_ && j.state_interfaces[1].name != "velocity")) {throw std::invalid_argument(j.name);}
      Joint axis{j.name + "/position", j.name + "/velocity", 0, 0};
      if (control_) {
        const auto & l = info_.limits.at(j.name);
        if (!l.has_position_limits || !std::isfinite(l.min_position) ||
          !std::isfinite(l.max_position) || l.min_position >= l.max_position)
        {
          throw std::invalid_argument("missing joint limits");
        }
        if (!l.has_velocity_limits || limits_.velocity > l.max_velocity + 1e-10)
        {
          throw std::invalid_argument("URDF limits: " + j.name);
        }
        axis.lower = l.min_position;
        axis.upper = l.max_position;
      }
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
    if (control_) {j.command_handle = get_command_interface_handle(j.pos);}
  }
  if (!commander_.init(host_)) {reportError(0); return Callback::ERROR;}
  fault_ = false;
  // Automatic enable affects both arms, including in single-arm mode.
  for (unsigned id : monitor_arms_) {
    if (!commander_.checkModel(id)) {
      reportError(id);
      closeSession();
      return Callback::ERROR;
    }
  }
  if (guarded_) {
    auto & session = guard_.session;
    bool ok = session.init(host_);
    for (auto id : monitor_arms_) {
      ArmFeedback status{};
      ok = ok && session.checkModel(id) && session.readStatus(id, status);
    }
    if (!ok) {
      RCLCPP_ERROR(get_logger(), "HY7 guard BoxID 1 %s rc=%d", session.operation(), session.error());
      closeSession();
      return Callback::ERROR;
    }
  }
  if (!snapshot()) {closeSession(); return Callback::ERROR;}
  return Callback::SUCCESS;
}

Callback HuayanHardware::on_activate(const State &)
{
  if (active_ || fault_ || !commander_.isConnected() || (control_ && !checkLimits())) {
    return Callback::ERROR;
  }
  if (control_ && auto_enable_) {
    if (!rclcpp::ok()) {return Callback::ERROR;}
    if (!commander_.preflightEnable(feedback_)) {reportError(0); return Callback::ERROR;}
    if (!checkStartupPose()) {return Callback::ERROR;}
    if (!rclcpp::ok()) {return Callback::ERROR;}
    if (!commander_.enableOnce()) {
      reportError(0);
      finishSession();
      return Callback::ERROR;
    }
    RCLCPP_INFO(get_logger(), "HY7 both arms enabled and stationary (FSM 33), %s",
      feedback_[0].fsm == 33 ? "already enabled, skipped GrpEnable" : "GrpEnable succeeded");
  }
  if (!snapshot(true) || (control_ && !rclcpp::ok())) {
    finishSession();
    return Callback::ERROR;
  }
  if (control_) {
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
    if (!commander_.waitForServo(arms_)) {
      RCLCPP_ERROR(get_logger(), "HY7 StartServo %s rc=%d",
        commander_.operation(), commander_.error());
      fault_ = true;
      finishSession();
      return Callback::ERROR;
    }
    const auto started = Clock::now();
    // StartServo can outlast the preflight sample. Never re-date an old measurement.
    bool ok = snapshot(true, true) && rclcpp::ok();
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
  }
  active_ = true;
  if (guarded_ && !startGuard()) {
    fault_ = true;
    finishSession();
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

Result HuayanHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (fault_) {return Result::ERROR;}
  std::lock_guard lock(primary_mutex_);
  const auto begin = Clock::now();
  const bool ok = active_ && guarded_ ? readMeasured() : snapshot();
  read_end_ = Clock::now();
  if (ok) {return Result::OK;}
  const auto result = fail("invalid feedback or expired guard");
  RCLCPP_ERROR(get_logger(), "Read elapsed=%.3f ms",
    std::chrono::duration<double, std::milli>(read_end_ - begin).count());
  return result;
}
Result HuayanHardware::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  if (fault_) {return Result::ERROR;}
  if (!control_ || !active_) {return Result::OK;}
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
  if (guarded_) {
    if (!have_measurement_) {return fail("write requires a new measured joint sample");}
    have_measurement_ = false;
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

#include "huayan_ros2_control/command.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include <rclcpp/logging.hpp>
#include <rclcpp/utilities.hpp>

#include "HR_Pro.h"

namespace huayan_ros2_control
{
namespace
{
constexpr double kDegToRad = 3.141592653589793 / 180.0;
constexpr double kCommandLimitMargin = 3.0 * kDegToRad;

bool isResettableError(int fsm)
{
  switch (static_cast<Fsm>(fsm)) {
    case Fsm::EmergencyStopped:
    case Fsm::SafetyIoError:
    case Fsm::Safeguarding:
    case Fsm::EtherCatError:
    case Fsm::CollisionStop:
    case Fsm::RobotError:
    case Fsm::PluginError:
    case Fsm::SafeMoveError:
      return true;
    default:
      return false;
  }
}

bool requiresOperatorAtStartup(int fsm)
{
  switch (static_cast<Fsm>(fsm)) {
    case Fsm::ControllerVersionError:
    case Fsm::OutsideSafeSpace:
    case Fsm::Moving:
    case Fsm::LongJogMoving:
    case Fsm::FreeDrive:
    case Fsm::Paused:
    case Fsm::ProgramRunning:
    case Fsm::ProgramHeld:
    case Fsm::ProgramStopped:
    case Fsm::PluginDisconnected:
    case Fsm::LoadIdentify:
    case Fsm::LowTemperature:
    case Fsm::ForceFreeDrive:
      return true;
    default:
      return false;
  }
}

JointsData emptySample()
{
  JointsData data{};
  std::fill_n(data.dJoint, MaxJointNums, NAN);
  return data;
}
}  // namespace

HY7CommanderRos2::HY7CommanderRos2()
: logger_(rclcpp::get_logger("HY7_System"))
{
}

HY7CommanderRos2::~HY7CommanderRos2()
{
  closeSession();
}

bool HY7CommanderRos2::check(const char * operation, int code)
{
  operation_ = operation;
  error_ = code;
  return code == 0;
}

bool HY7CommanderRos2::open()
{
  connected_ = check("Connect", HRIF_Connect(0, device_ip_.c_str(), 10003));
  return connected_;
}

bool HY7CommanderRos2::disconnect()
{
  if (!connected_) {return true;}
  if (!check("DisConnect", HRIF_DisConnect(0))) {return false;}
  connected_ = false;
  return true;
}

bool HY7CommanderRos2::reportError(unsigned id)
{
  RCLCPP_ERROR(logger_, "HY7 arm=%u %s rc=%d", id, operation_, error_);
  return false;
}

bool HY7CommanderRos2::checkModel(unsigned id)
{
  std::string name;
  return check("ReadRobotModelRbt", HRIF_ReadRobotModelRbt(0, id, name)) &&
         (name == (id ? "HY7_R" : "HY7_L") || check("unexpected HY7 model", -1));
}

bool HY7CommanderRos2::readJointRange(
  unsigned id, JointArray & lower, JointArray & upper)
{
  std::vector<double> hi, lo, tcp_hi, tcp_lo;
  if (!check("ReadMaxRange", HRIF_ReadMaxRange_nJ(0, id, hi, lo, tcp_hi, tcp_lo))) {return false;}
  if (lo.size() != 7 || hi.size() != 7) {return check("range axis count", -1);}
  for (size_t k = 0; k < 7; ++k) {
    if (!std::isfinite(lo[k]) || !std::isfinite(hi[k]) || hi[k] < lo[k]) {
      return check("invalid joint range at axis", k + 1);
    }
    lower[k] = lo[k] * kDegToRad;
    upper[k] = hi[k] * kDegToRad;
  }
  return true;
}

bool HY7CommanderRos2::readJoints(unsigned id, ArmFeedback & feedback, bool read_velocity)
{
  auto q = emptySample(), v = emptySample();
  if (!check("ReadActJointPos", HRIF_ReadActJointPos_nJ(0, id, q)) ||
    (read_velocity && !check("ReadActJointVel", HRIF_ReadActJointVel_nJ(0, id, v)))) {return false;}
  for (size_t k = 0; k < 7; ++k) {
    feedback.position[k] = q.dJoint[k] * kDegToRad;
    feedback.velocity[k] = read_velocity ? v.dJoint[k] * kDegToRad : NAN;
    if (!std::isfinite(feedback.position[k]) || (read_velocity && !std::isfinite(feedback.velocity[k]))) {
      return check("invalid feedback at axis", k + 1);
    }
  }
  return true;
}

bool HY7CommanderRos2::enableOnce()
{
  if (!connected_) {return check("enable not permitted", -1);}
  disable_failed_ = false;
  int fsm = -1;
  if (!readFsm(fsm)) {
    disable_pending_ = false;
    return false;
  }
  if (fsm == static_cast<int>(Fsm::Standby)) {
    disable_pending_ = true;
    return true;
  }
  const bool accepted = check("GrpEnable", HRIF_GrpEnable(0, 0));
  disable_pending_ = accepted;
  return accepted;
}

bool HY7CommanderRos2::finishEnable()
{
  if (!disable_pending_) {return !disable_failed_;}
  int fsm = -1;
  if (!readFsm(fsm)) {
    disable_pending_ = false;
    disable_failed_ = true;
    return false;
  }
  if (fsm == static_cast<int>(Fsm::Disabled)) {
    disable_pending_ = false;
    disable_failed_ = false;
    return true;
  }
  if (!waitForFsm(static_cast<int>(Fsm::Standby), std::chrono::seconds(30), fsm)) {
    disable_pending_ = false;
    disable_failed_ = true;
    return false;
  }
  const bool accepted = check("GrpDisable", HRIF_GrpDisable(0, 0));
  disable_pending_ = false;
  disable_failed_ = !accepted;
  if (!accepted) {return false;}
  if (!waitForFsm(static_cast<int>(Fsm::Disabled), std::chrono::seconds(30), fsm)) {
    disable_failed_ = true;
    return false;
  }
  return true;
}

bool HY7CommanderRos2::readFsm(int & fsm)
{
  const bool ok = check("ReadCurFSMFromCPS", HRIF_ReadCurFSMFromCPS(0, 0, fsm));
  if (ok) {last_fsm_ = fsm;}
  return ok;
}

bool HY7CommanderRos2::waitForFsm(int target, std::chrono::milliseconds timeout, int & fsm)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    if (!readFsm(fsm)) {return false;}
    if (fsm == target) {return true;}
    if (std::chrono::steady_clock::now() >= deadline) {return false;}
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

bool HY7CommanderRos2::startServo(unsigned id, double cycle_s)
{
  return check("StartServo", HRIF_StartServo(0, id, cycle_s, 0.05));
}

bool HY7CommanderRos2::servoJ(unsigned id, const JointArray & target)
{
  JointsData data{};
  for (size_t k = 0; k < 7; ++k) {
    data.dJoint[k] = target[k] / kDegToRad;
  }
  return check("PushServoJ", HRIF_PushServoJ_nJ(0, id, data));
}

HY7CommanderRos2::StopResult HY7CommanderRos2::stop()
{
  active_ = false;
  StopResult result;
  {
    std::lock_guard lock(primary_mutex_);
    result = requestStops();
  }
  return result;
}

HY7CommanderRos2::StopResult HY7CommanderRos2::requestStops()
{
  if (second_stop_pending_) {return StopResult::SecondStateRejection;}
  constexpr int command_prohibited_in_state = 40102;
  auto result = StopResult::Accepted;
  bool left_accepted = false;
  for (auto id : arms_) {
    if (!started_[id]) {continue;}
    const int rc = HRIF_GrpStop(0, id);
    started_[id] = rc != 0;
    if (id == 0 && rc == 0) {left_accepted = true;}
    if (rc == 0) {continue;}
    const bool second_state_rejection = id == 1 && left_accepted &&
      rc == command_prohibited_in_state && disable_pending_;
    if (!second_state_rejection) {
      RCLCPP_WARN(logger_, "HY7 arm=%u GrpStop rc=%d", id, rc);
    }
    result = second_state_rejection ? StopResult::SecondStateRejection : StopResult::Failed;
  }
  second_stop_pending_ = result == StopResult::SecondStateRejection;
  if (result == StopResult::Failed) {fault_ = true;}
  return result;
}

bool HY7CommanderRos2::finishSession()
{
  const auto result = stop();
  if (!disable_pending_) {
    return result == StopResult::Accepted && !disable_failed_;
  }
  const bool verified = finishEnable();
  if (!verified) {
    fault_ = true;
    if (error_ != 0) {
      RCLCPP_ERROR(logger_, "HY7 disable failed: %s rc=%d FSM=%d. Check both arms on site.",
        operation_, error_, last_fsm_);
    } else {
      RCLCPP_ERROR(logger_, "HY7 disable did not finish: FSM=%d. Check both arms on site.", last_fsm_);
    }
    return false;
  }
  second_stop_pending_ = false;
  started_ = {};
  return result != StopResult::Failed;
}

bool HY7CommanderRos2::closeSession()
{
  bool ok = finishSession();
  if (!disconnect()) {return reportError(0);}
  started_ = {};
  return ok;
}

hardware_interface::return_type HY7CommanderRos2::fail(const char * why)
{
  if (!fault_.exchange(true)) {requestStops();}
  RCLCPP_ERROR(logger_, "HY7 stopped command output: %s", why);
  return hardware_interface::return_type::ERROR;
}

bool HY7CommanderRos2::loadJointLimits()
{
  for (size_t i = 0; i < arms_.size(); ++i) {
    JointArray lower {}, upper {};
    if (!readJointRange(arms_[i], lower, upper)) {return reportError(arms_[i]);}
    for (size_t k = 0; k < 7; ++k) {
      auto & j = joints_[i * 7 + k];
      j.lower = lower[k];
      j.upper = upper[k];
      j.command_lower = lower[k] + kCommandLimitMargin;
      j.command_upper = upper[k] - kCommandLimitMargin;
      if (j.command_lower >= j.command_upper) {
        RCLCPP_ERROR(logger_, "%s controller range [%g, %g] is too small for a 3 degree command margin",
          j.pos.c_str(), j.lower, j.upper);
        return false;
      }
    }
  }
  return true;
}

bool HY7CommanderRos2::prepareController()
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
  int fsm = -1;
  if (!readFsm(fsm)) {return reportError(0);}
  const auto sdkOk = [this](const char * operation, int rc) {
    if (rc == 0) {return true;}
    RCLCPP_ERROR(logger_, "HY7 %s rc=%d", operation, rc);
    return false;
  };
  bool reset_attempted = false;
  int previous = -1;
  for (;;) {
    if (!rclcpp::ok()) {return false;}
    const auto state = static_cast<Fsm>(fsm);
    if (state == Fsm::Disabled || state == Fsm::Standby) {return true;}
    if (isResettableError(fsm)) {
      if (reset_attempted) {
        RCLCPP_ERROR(logger_,
          "HY7 controller error persists after reset: FSM=%d. Check both arms on site.", fsm);
        return false;
      }
      if (!checkSafetyInputs(fsm)) {return false;}
      RCLCPP_WARN(logger_, "HY7 controller error FSM=%d; attempting reset", fsm);
      reset_attempted = true;
      if (!sdkOk("GrpReset", HRIF_GrpReset(0, 0))) {return false;}
      const auto reset_deadline = std::min(
        deadline, std::chrono::steady_clock::now() + std::chrono::seconds(10));
      do {
        if (!rclcpp::ok()) {return false;}
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (!readFsm(fsm)) {return reportError(0);}
      } while (isResettableError(fsm) && std::chrono::steady_clock::now() < reset_deadline);
      if (isResettableError(fsm)) {
        RCLCPP_ERROR(logger_,
          "HY7 controller remained in error FSM=%d after reset. Check both arms on site.", fsm);
        return false;
      }
      previous = -1;
      continue;
    }
    if (requiresOperatorAtStartup(fsm)) {
      RCLCPP_ERROR(logger_,
        "HY7 controller is in FSM=%d; exit teach/free-drive/program mode or clear the fault before starting", fsm);
      return false;
    }
    if (fsm != previous) {
      bool ok = true;
      switch (static_cast<Fsm>(fsm)) {
        case Fsm::BoxDisconnected:
          if (!checkSafetyInputs(fsm)) {return false;}
          RCLCPP_INFO(logger_, "HY7 control box disconnected (FSM=2); connecting");
          ok = sdkOk("Connect2Box", HRIF_Connect2Box(0));
          break;
        case Fsm::Blackout:
          if (!checkSafetyInputs(fsm)) {return false;}
          RCLCPP_INFO(logger_, "HY7 robot body is powered off (FSM=7); powering on");
          ok = sdkOk("Electrify", HRIF_Electrify(0));
          break;
        case Fsm::ControllerDisconnected:
          if (!checkSafetyInputs(fsm)) {return false;}
          RCLCPP_INFO(logger_, "HY7 controller is not initialized (FSM=14); initializing");
          ok = sdkOk("Connect2Controller", HRIF_Connect2Controller(0));
          break;
        default:
          break;
      }
      if (!ok) {return false;}
    }
    previous = fsm;
    if (std::chrono::steady_clock::now() >= deadline) {
      RCLCPP_ERROR(logger_,
        "HY7 controller did not reach Disabled(24) or Standby(33) within 60 s; current FSM=%d", fsm);
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (!readFsm(fsm)) {return reportError(0);}
  }
}

bool HY7CommanderRos2::checkSafetyInputs(int fsm)
{
  int estop_error = 0, esto = 0, safeguard_error = 0, guard = 0;
  if (!check("ReadEmergencyInfo",
    HRIF_ReadEmergencyInfo(0, 0, estop_error, esto, safeguard_error, guard))) {return reportError(0);}
  const bool estop = estop_error != 0 || esto != 0;
  const bool safeguard = safeguard_error != 0 || guard != 0;
  if (estop || safeguard) {
    RCLCPP_ERROR(logger_,
      "HY7 controller FSM=%d with safety input active (estop=%d safeguard=%d). "
      "Release the emergency stop/safeguard before starting.", fsm, estop, safeguard);
    return false;
  }
  return true;
}

bool HY7CommanderRos2::checkStartupPose() const
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    const auto & j = joints_[i];
    const double q = feedback_[arms_[i / 7]].position[i % 7];
    if (q < j.lower || q > j.upper) {
      RCLCPP_ERROR(logger_, "%s cannot synchronize position %g outside [%g, %g]",
        j.pos.c_str(), q, j.lower, j.upper);
      return false;
    }
  }
  return true;
}

bool HY7CommanderRos2::snapshot()
{
  if (!connected_ || fault_) {return false;}
  for (auto id : arms_) {
    if (!readJoints(id, feedback_[id], export_velocity_)) {return reportError(id);}
  }
  for (size_t i = 0; i < joints_.size(); ++i) {
    auto & j = joints_[i];
    j.q = feedback_[arms_[i / 7]].position[i % 7];
    if (!j.position_handle->set_value(j.q, false) ||
      (export_velocity_ && !j.velocity_handle->set_value(feedback_[arms_[i / 7]].velocity[i % 7], false))) {
      return false;
    }
  }
  return true;
}

bool HY7CommanderRos2::push(bool first)
{
  Targets target {};
  if (!collectTargets(target, first)) {return false;}
  for (size_t i = 0; i < arms_.size(); ++i) {
    auto id = arms_[i];
    if (fault_) {return false;}
    if (!servoJ(id, target[i])) {return reportError(id);}
  }
  return !fault_;
}

bool HY7CommanderRos2::collectTargets(Targets & target, bool first)
{
  for (size_t n = 0; n < joints_.size(); ++n) {
    auto & j = joints_[n];
    auto & q = target[n / 7][n % 7];
    if (first) {
      q = j.q;
    } else if (!j.command_handle->get_value(q, false)) {
      return false;
    }
    if (!std::isfinite(q)) {
      RCLCPP_ERROR(logger_, "%s rejected non-finite command", j.pos.c_str());
      return false;
    }
    if (q < j.command_lower || q > j.command_upper) {
      const double clipped = std::clamp(q, j.command_lower, j.command_upper);
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
        "%s clipped command %g to %g within command range [%g, %g]",
        j.pos.c_str(), q, clipped, j.command_lower, j.command_upper);
      q = clipped;
    }
  }
  return true;
}
}  // namespace huayan_ros2_control

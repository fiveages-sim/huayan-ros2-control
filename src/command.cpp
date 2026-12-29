#include "huayan_ros2_control/command.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <thread>
#include <cmath>
#include <vector>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include "HR_Pro.h"

namespace huayan_ros2_control
{
namespace
{
std::atomic_flag in_use[2] = {ATOMIC_FLAG_INIT, ATOMIC_FLAG_INIT};

constexpr const char * session_lock_path = "/tmp/huayan-hy7-session.lock";

bool acquireSessionLock(int & fd)
{
  fd = open(session_lock_path, O_RDWR | O_CREAT | O_NOFOLLOW | O_CLOEXEC | O_NONBLOCK, 0600);
  if (fd < 0) {return false;}
  struct stat st {};
  if (flock(fd, LOCK_EX | LOCK_NB) != 0 || fstat(fd, &st) != 0 ||
    !S_ISREG(st.st_mode) || st.st_uid != geteuid() || st.st_nlink != 1)
  {
    close(fd);
    fd = -1;
    return false;
  }
  return true;
}

void releaseSessionLock(int & fd)
{
  if (fd >= 0) {close(fd);}
  fd = -1;
}

JointsData emptySample()
{
  JointsData data{};
  std::fill_n(data.dJoint, MaxJointNums, NAN);
  return data;
}
}  // namespace

HY7FeedbackSession::~HY7FeedbackSession()
{
  disconnect();
}

bool HY7FeedbackSession::check(const char * operation, int code)
{
  operation_ = operation;
  error_ = code;
  return code == 0;
}

bool HY7FeedbackSession::init(const std::string & host)
{
  if (in_use[box_].test_and_set()) {return check("BoxID already in use", -1);}
  if (box_ == 0 && !acquireSessionLock(lock_fd_)) {
    in_use[box_].clear();
    return check("HY7 session lock unavailable", -1);
  }
  connected_ = check("Connect", HRIF_Connect(box_, host.c_str(), 10003));
  if (!connected_) {
    releaseSessionLock(lock_fd_);
    in_use[box_].clear();
  }
  return connected_;
}

bool HY7FeedbackSession::disconnect()
{
  if (!connected_) {releaseSessionLock(lock_fd_); return true;}
  if (!check("DisConnect", HRIF_DisConnect(box_))) {return false;}
  connected_ = false;
  releaseSessionLock(lock_fd_);
  in_use[box_].clear();
  return true;
}

bool HY7FeedbackSession::checkModel(unsigned id)
{
  std::string name;
  return check("ReadRobotModelRbt", HRIF_ReadRobotModelRbt(box_, id, name)) &&
         (name == (id ? "HY7_R" : "HY7_L") || check("unexpected HY7 model", -1));
}

bool HY7CommanderRos2::checkLimits(
  unsigned id, const JointArray & lower,
  const JointArray & upper, const MotionLimits & limits)
{
  std::vector<double> hi, lo, tcp_hi, tcp_lo;
  auto v = emptySample(), a = emptySample(), j = emptySample();
  auto hard_v = emptySample(), hard_a = emptySample(), hard_j = emptySample();
  if (!check("ReadMaxRange", HRIF_ReadMaxRange_nJ(0, id, hi, lo, tcp_hi, tcp_lo)) ||
    !check("ReadJointVelLimit", HRIF_ReadJointVelLimit_nJ(0, id, hard_v, hard_a, hard_j)) ||
    !check("ReadJointMaxVel", HRIF_ReadJointMaxVel_nJ(0, id, v)) ||
    !check("ReadJointMaxAcc", HRIF_ReadJointMaxAcc_nJ(0, id, a)) ||
    !check("ReadJointMaxJerk", HRIF_ReadJointMaxJerk_nJ(0, id, j))) {return false;}
  if (lo.size() != 7 || hi.size() != 7) {return check("range axis count", -1);}
  for (size_t k = 0; k < 7; ++k) {
    auto fits = [k](double request, const JointsData & actual, const JointsData & hard) {
        return std::isfinite(actual.dJoint[k]) && std::isfinite(hard.dJoint[k]) &&
               request <= rad * std::min(actual.dJoint[k], hard.dJoint[k]) + 1e-12;
      };
    if (!std::isfinite(lo[k]) || !std::isfinite(hi[k]) ||
      lower[k] < lo[k] * rad - 1e-10 || upper[k] > hi[k] * rad + 1e-10 ||
      !fits(limits.velocity, v, hard_v) || !fits(limits.acceleration, a, hard_a) ||
      !fits(limits.jerk, j, hard_j)) {return check("controller limits exceeded at axis", k + 1);}
  }
  return true;
}

bool HY7FeedbackSession::readStatus(unsigned id, ArmFeedback & feedback)
{
  int a[13], e = -1, s = -1, g = -1, h = -1;
  std::fill_n(a, 13, -1);
  feedback.fsm = -1;
  if (!check("ReadRobotState", HRIF_ReadRobotState(box_, id, a[0], a[1], a[2], a[3], a[4], a[5],
                a[6], a[7], a[8], a[9], a[10], a[11], a[12])) ||
    !check("ReadCurFSMFromCPS", HRIF_ReadCurFSMFromCPS(box_, id, feedback.fsm)) ||
    !check("ReadEmergencyInfo", HRIF_ReadEmergencyInfo(box_, id, e, s, g, h))) {return false;}
  feedback.moving = a[0] != 0;
  feedback.brake = a[5];
  feedback.safe = !e && !s && !g && !h && !a[2] && !a[3] && !a[6] &&
    !a[7] && !a[8] && a[9] == 1 && a[10] == 1;
  feedback.ready = feedback.safe && a[1] == 1;
  feedback.disabled = a[1] == 0;
  return true;
}

bool HY7FeedbackSession::getCurrentJointStatus(unsigned id, ArmFeedback & feedback, bool read_velocity)
{
  return readStatus(id, feedback) && readJoints(id, feedback, read_velocity);
}

bool HY7FeedbackSession::readJoints(unsigned id, ArmFeedback & feedback, bool read_velocity)
{
  auto q = emptySample(), v = emptySample();
  if (!check("ReadActJointPos", HRIF_ReadActJointPos_nJ(box_, id, q)) ||
    (read_velocity && !check("ReadActJointVel", HRIF_ReadActJointVel_nJ(box_, id, v)))) {return false;}
  for (size_t k = 0; k < 7; ++k) {
    feedback.position[k] = q.dJoint[k] * rad;
    feedback.velocity[k] = read_velocity ? v.dJoint[k] * rad : NAN;
    if (!std::isfinite(feedback.position[k]) || (read_velocity && !std::isfinite(feedback.velocity[k]))) {
      return check("invalid feedback at axis", k + 1);
    }
  }
  return true;
}

// The controller FSM is shared. Both arms must agree on enable and motion flags.
int HY7CommanderRos2::waitForState(Phase phase)
{
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  const bool enabling = phase == Phase::Enabling;
  const int target = phase == Phase::Disabling ? 24 : 33;
  int matched = -1;
  int samples = 0;
  while (std::chrono::steady_clock::now() < deadline) {
    ArmFeedback left{}, right{};
    if (!readStatus(0, left) || !readStatus(1, right)) {return 0;}
    if (!left.safe || !right.safe) {return check("unsafe controller state", -1);}
    if (enabling && (left.moving || right.moving)) {return check("not stationary", -1);}
    const bool disabled = left.disabled && right.disabled &&
      left.brake == 0 && right.brake == 0;
    const bool ready = left.ready && right.ready;
    const bool matches = left.fsm == right.fsm && !left.moving && !right.moving &&
      ((left.fsm == target && (target == 24 ? disabled : ready)) ||
      (phase == Phase::Stopping && left.fsm == 24 && disabled));
    if (matches) {
      if (matched == left.fsm) {++samples;} else {matched = left.fsm; samples = 1;}
      if (samples >= 3) {return left.fsm;}
    } else {
      matched = -1;
      samples = 0;
    }
    for (int state : {left.fsm, right.fsm}) {
      // The vendor state example lists faults but does not enumerate all transitions.
      switch (state) {
        case 2: case 5: case 7: case 10: case 12: case 14: case 16: case 17:
        case 20: case 21: case 22: case 26: case 31: case 32: case 34: case 36:
        case 39: case 40: case 43: case 52:
          return check("unsafe or incompatible controller FSM", state);
        default:
          if (state < 0 || (enabling && state == 25)) {
            return check("unexpected controller FSM", state);
          }
      }
    }
    std::this_thread::sleep_for(50ms);
  }
  return check("controller state timeout", target);
}

bool HY7CommanderRos2::preflightEnable(std::array<ArmFeedback, 2> & feedback)
{
  if (!isConnected() || enable_attempted_) {return check("enable not permitted", -1);}
  enable_attempted_ = true;
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  int previous = -1;
  int samples = 0;
  while (std::chrono::steady_clock::now() < deadline) {
    int state = -1;
    for (unsigned id : {0u, 1u}) {
      auto & fb = feedback[id];
      if (!getCurrentJointStatus(id, fb)) {return false;}
      const bool disabled = fb.fsm == 24 && fb.disabled && fb.brake == 0;
      const bool enabled = fb.fsm == 33 && fb.ready;
      if (!fb.safe || fb.moving || !(disabled || enabled)) {
        return check("expected safe stationary arms in FSM 24 or 33", fb.fsm);
      }
      if (id == 0) {
        state = fb.fsm;
      } else if (fb.fsm != state) {
        return check("inconsistent arm states at startup", fb.fsm);
      }
    }
    if (previous != -1 && state != previous) {
      return check("controller state changed during enable preflight", state);
    }
    previous = state;
    if (++samples >= 3) {
      prepared_ = state == 33 ? EnableAction::Adopt : EnableAction::Enable;
      return true;
    }
    std::this_thread::sleep_for(50ms);
  }
  return check("controller state timeout", previous);
}

bool HY7CommanderRos2::waitForServo(const std::vector<unsigned> & arms)
{
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < deadline) {
    bool all_moving = true;
    for (auto id : arms) {
      ArmFeedback fb{};
      if (!readStatus(id, fb)) {return false;}
      if (!fb.safe) {return check("unsafe controller state before Servo", fb.fsm);}
      if (fb.fsm == 25) {
        if (!fb.ready) {return check("servo state not enabled", fb.fsm);}
      } else if (fb.fsm == 33) {
        if (!fb.ready) {return check("standby not enabled", fb.fsm);}
        if (fb.moving) {return check("standby not stationary", fb.fsm);}
        all_moving = false;
      } else if (fb.fsm == 23) {
        all_moving = false;
      } else {
        return check("unexpected controller FSM before Servo", fb.fsm);
      }
    }
    if (all_moving) {return true;}
    std::this_thread::sleep_for(10ms);
  }
  return check("controller state timeout", 25);
}

bool HY7CommanderRos2::enableOnce()
{
  if (!isConnected() || prepared_ == EnableAction::None) {
    return check("missing enable preflight", -1);
  }
  const auto action = prepared_;
  prepared_ = EnableAction::None;
  // Both paths own shutdown. A lost enable reply may conceal an accepted request.
  disable_failed_ = false;
  disable_pending_ = true;
  if (action == EnableAction::Adopt) {return true;}
  return check("GrpEnable", HRIF_GrpEnable(0, 0)) && waitForState(Phase::Enabling) == 33;
}

bool HY7CommanderRos2::finishEnable()
{
  if (!disable_pending_) {return !disable_failed_;}
  const int state = waitForState(Phase::Stopping);
  if (state != 33) {
    disable_pending_ = false;
    const bool off = state == 24;
    disable_failed_ = !off;
    return off;
  }
  const bool accepted = check("GrpDisable", HRIF_GrpDisable(0, 0));
  const int disable_error = error();
  const bool off = waitForState(Phase::Disabling) == 24;
  if (!accepted) {check("GrpDisable", disable_error);}
  disable_pending_ = false;
  if (!accepted || !off) {
    disable_failed_ = true;
    return false;
  }
  disable_failed_ = false;
  return true;
}

bool HY7CommanderRos2::startServo(unsigned id, double cycle_s)
{
  return check("StartServo", HRIF_StartServo(0, id, cycle_s, 0.05));
}

bool HY7CommanderRos2::servoJ(unsigned id, const JointArray & target)
{
  JointsData data{};
  for (size_t k = 0; k < 7; ++k) {
    data.dJoint[k] = target[k] / rad;
  }
  return check("PushServoJ", HRIF_PushServoJ_nJ(0, id, data));
}

int HY7CommanderRos2::stop(unsigned id)
{
  return HRIF_GrpStop(0, id);
}
}  // namespace huayan_ros2_control

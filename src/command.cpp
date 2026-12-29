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

bool HY7FeedbackSession::init(const std::string & device_ip)
{
  if (in_use[box_].test_and_set()) {return check("BoxID already in use", -1);}
  if (box_ == 0 && !acquireSessionLock(lock_fd_)) {
    in_use[box_].clear();
    return check("HY7 session lock unavailable", -1);
  }
  connected_ = check("Connect", HRIF_Connect(box_, device_ip.c_str(), 10003));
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
    lower[k] = lo[k] * rad;
    upper[k] = hi[k] * rad;
  }
  return true;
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

bool HY7CommanderRos2::enableOnce()
{
  if (!isConnected()) {return check("enable not permitted", -1);}
  disable_failed_ = false;
  disable_pending_ = true;
  return check("GrpEnable", HRIF_GrpEnable(0, 0));
}

bool HY7CommanderRos2::finishEnable()
{
  if (!disable_pending_) {return !disable_failed_;}
  const bool accepted = check("GrpDisable", HRIF_GrpDisable(0, 0));
  disable_pending_ = false;
  disable_failed_ = !accepted;
  return accepted;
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

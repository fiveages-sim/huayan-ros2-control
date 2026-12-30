#include "huayan_ros2_control/command.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <locale>
#include <sstream>
#include <thread>
#include <vector>

#include <rclcpp/logging.hpp>
#include <rclcpp/utilities.hpp>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include "HR_Pro.h"

namespace huayan_ros2_control
{
namespace
{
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

std::uint32_t readLe32(const std::uint8_t * data)
{
  return static_cast<std::uint32_t>(data[0]) |
         (static_cast<std::uint32_t>(data[1]) << 8) |
         (static_cast<std::uint32_t>(data[2]) << 16) |
         (static_cast<std::uint32_t>(data[3]) << 24);
}

double readLeDouble(const std::uint8_t * data)
{
  double value = 0;
  std::memcpy(&value, data, sizeof(value));
  return value;
}

bool setNonBlocking(int fd)
{
  const int flags = ::fcntl(fd, F_GETFL, 0);
  return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

int connectTcp(const std::string & host, std::uint16_t port, std::chrono::milliseconds timeout)
{
  const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) {return -1;}
  const int one = 1;
  (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
    const int saved = errno;
    ::close(fd);
    errno = saved;
    return -1;
  }
  sockaddr_in address {};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  if (::inet_pton(AF_INET, host.c_str(), &address.sin_addr) != 1) {
    ::close(fd);
    errno = EINVAL;
    return -1;
  }
  int result = ::connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address));
  if (result != 0 && errno != EINPROGRESS && errno != EINTR) {
    const int saved = errno;
    ::close(fd);
    errno = saved;
    return -1;
  }
  if (result != 0) {
    pollfd pfd {fd, POLLOUT, 0};
    int polled = 0;
    do {
      polled = ::poll(&pfd, 1, static_cast<int>(timeout.count()));
    } while (polled < 0 && errno == EINTR);
    if (polled <= 0) {
      const int saved = polled == 0 ? ETIMEDOUT : errno;
      ::close(fd);
      errno = saved;
      return -1;
    }
    int socket_error = 0;
    socklen_t length = sizeof(socket_error);
    if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &socket_error, &length) != 0) {
      const int saved = errno;
      ::close(fd);
      errno = saved;
      return -1;
    }
    if (socket_error != 0) {
      ::close(fd);
      errno = socket_error;
      return -1;
    }
  }
  if (::fcntl(fd, F_SETFL, flags) < 0) {
    const int saved = errno;
    ::close(fd);
    errno = saved;
    return -1;
  }
  return fd;
}

bool sendAll(int fd, const std::string & data)
{
  std::size_t sent = 0;
  while (sent < data.size()) {
    const ssize_t count = ::send(
      fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
    if (count > 0) {
      sent += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) {continue;}
    return false;
  }
  return true;
}

std::string startServoCommand(unsigned id)
{
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << "StartServo," << id << ',' << constants::kServoGain << ',' <<
    constants::kServoLookahead << ',' << constants::kServoMode << ",;";
  return stream.str();
}

std::string pushServoJCommand(unsigned id, const JointArray & target)
{
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << "PushServoJ," << id << std::fixed <<
    std::setprecision(constants::kServoCommandDecimals);
  for (const double value : target) {stream << ',' << value / constants::kDegToRad;}
  for (std::size_t i = 0; i < constants::kServoPaddingCount; ++i) {stream << ",0";}
  stream << ",;";
  return stream.str();
}

std::string stopServoCommand(unsigned id)
{
  return "StopServo," + std::to_string(id) + ",;";
}
}  // namespace

HY7CommanderRos2::HY7CommanderRos2()
: logger_(rclcpp::get_logger("HY7_System"))
{
  servo_fds_.fill(-1);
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
  connected_ = check("Connect", HRIF_Connect(constants::kBoxId, device_ip_.c_str(), constants::kControlPort));
  return connected_;
}

bool HY7CommanderRos2::disconnect()
{
  if (!connected_) {return true;}
  if (!check("DisConnect", HRIF_DisConnect(constants::kBoxId))) {return false;}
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
  return check("ReadRobotModelRbt", HRIF_ReadRobotModelRbt(constants::kBoxId, id, name)) &&
         (name == (id ? "HY7_R" : "HY7_L") || check("unexpected HY7 model", -1));
}

bool HY7CommanderRos2::readJointRange(
  unsigned id, JointArray & lower, JointArray & upper)
{
  std::vector<double> hi, lo, tcp_hi, tcp_lo;
  if (!check("ReadMaxRange", HRIF_ReadMaxRange_nJ(constants::kBoxId, id, hi, lo, tcp_hi, tcp_lo))) {return false;}
  if (lo.size() != 7 || hi.size() != 7) {return check("range axis count", -1);}
  for (size_t k = 0; k < 7; ++k) {
    if (!std::isfinite(lo[k]) || !std::isfinite(hi[k]) || hi[k] < lo[k]) {
      return check("invalid joint range at axis", k + 1);
    }
    lower[k] = lo[k] * constants::kDegToRad;
    upper[k] = hi[k] * constants::kDegToRad;
  }
  return true;
}

bool HY7CommanderRos2::readJoints(unsigned id, ArmFeedback & feedback, bool read_velocity)
{
  auto q = emptySample(), v = emptySample();
  if (!check("ReadActJointPos", HRIF_ReadActJointPos_nJ(constants::kBoxId, id, q)) ||
    (read_velocity && !check("ReadActJointVel", HRIF_ReadActJointVel_nJ(constants::kBoxId, id, v)))) {return false;}
  for (size_t k = 0; k < 7; ++k) {
    feedback.position[k] = q.dJoint[k] * constants::kDegToRad;
    feedback.velocity[k] = read_velocity ? v.dJoint[k] * constants::kDegToRad : NAN;
    if (!std::isfinite(feedback.position[k]) || (read_velocity && !std::isfinite(feedback.velocity[k]))) {
      return check("invalid feedback at axis", k + 1);
    }
  }
  return true;
}

bool HY7CommanderRos2::readStreamJoints(
  unsigned id, ArmFeedback & feedback, bool read_velocity)
{
  if (!high_speed_open_) {return check("state stream not open", -1);}
  auto & channel = state_channels_[id];
  if (channel.failed) {return check("state stream failed", -1);}
  ArmFeedback sample {};
  std::chrono::steady_clock::time_point received;
  {
    std::lock_guard lock(channel.mutex);
    if (channel.sequence == 0) {return check("state stream has no data", -1);}
    sample = channel.feedback;
    received = channel.received;
  }
  if (std::chrono::steady_clock::now() - received > constants::kStateStaleTimeout) {
    return check("state stream stale", -1);
  }
  if (channel.failed) {return check("state stream failed", -1);}
  for (size_t k = 0; k < constants::kJointCount; ++k) {
    if (!std::isfinite(sample.position[k]) ||
      (read_velocity && !std::isfinite(sample.velocity[k])))
    {
      return check("invalid state stream feedback at axis", static_cast<int>(k + 1));
    }
    feedback.position[k] = sample.position[k];
    feedback.velocity[k] = read_velocity ? sample.velocity[k] : NAN;
  }
  return true;
}

bool HY7CommanderRos2::openStateChannel(unsigned id)
{
  auto & channel = state_channels_[id];
  const int fd = connectTcp(
    device_ip_, constants::kStatePorts[id], constants::kConnectTimeout);
  if (fd < 0) {
    const int saved = errno;
    RCLCPP_ERROR(logger_, "HY7 arm=%u state port %u connect failed: %s",
      id, static_cast<unsigned>(constants::kStatePorts[id]), std::strerror(saved));
    return check("ConnectStatePort", -saved);
  }
  if (!setNonBlocking(fd)) {
    const int saved = errno;
    ::close(fd);
    RCLCPP_ERROR(logger_, "HY7 arm=%u state port nonblocking failed: %s",
      id, std::strerror(saved));
    return check("ConfigureStatePort", -saved);
  }
  channel.stop = false;
  channel.failed = false;
  {
    std::lock_guard lock(channel.mutex);
    channel.sequence = 0;
    channel.feedback = {};
    channel.received = {};
  }
  channel.fd = fd;
  try {
    channel.thread = std::thread(&HY7CommanderRos2::stateLoop, this, id);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(logger_, "HY7 arm=%u state thread failed: %s", id, ex.what());
    ::close(fd);
    channel.fd = -1;
    return check("StartStateThread", -1);
  }
  return true;
}

void HY7CommanderRos2::stateLoop(unsigned id)
{
  auto & channel = state_channels_[id];
  std::vector<std::uint8_t> buffer;
  buffer.reserve(2 * constants::kStateBodyBytes);
  bool failed = false;
  std::string failure;
  const auto fail = [&](const std::string & reason) {
      if (!channel.stop) {
        failed = true;
        failure = reason;
      }
    };
  while (!channel.stop) {
    pollfd polled {channel.fd, POLLIN, 0};
    int ready = 0;
    do {
      ready = ::poll(&polled, 1, static_cast<int>(constants::kStatePollInterval.count()));
    } while (ready < 0 && errno == EINTR);
    if (ready < 0) {
      fail(std::string("poll: ") + std::strerror(errno));
      break;
    }
    if (ready == 0) {continue;}
    if (polled.revents & (POLLERR | POLLNVAL)) {
      fail("socket error");
      break;
    }
    if (!(polled.revents & POLLIN) && (polled.revents & POLLHUP)) {
      fail("state stream closed");
      break;
    }
    if (polled.revents & POLLIN) {
      std::uint8_t chunk[4096];
      const ssize_t count = ::recv(channel.fd, chunk, sizeof(chunk), 0);
      if (count > 0) {
        buffer.insert(buffer.end(), chunk, chunk + count);
      } else if (count == 0) {
        fail("state stream closed");
        break;
      } else if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
        fail(std::string("recv: ") + std::strerror(errno));
        break;
      } else {
        continue;
      }
    }

    std::size_t offset = 0;
    bool have_frame = false;
    ArmFeedback latest {};
    while (buffer.size() - offset >= constants::kStateHeaderBytes) {
      const std::uint8_t * header = buffer.data() + offset;
      if (readLe32(header) != constants::kStateMagic) {++offset; continue;}
      const std::uint32_t message_size = readLe32(header + 4);
      const std::uint32_t data_size = readLe32(header + 8);
      const bool known_body = data_size == constants::kStateBodyBytes ||
        data_size == constants::kStateLegacyBodyBytes;
      if (!known_body || message_size != constants::kStateHeaderBytes + data_size) {
        ++offset;
        continue;
      }
      const std::size_t frame_size = constants::kStateHeaderBytes + data_size;
      if (buffer.size() - offset < frame_size) {break;}
      const std::uint8_t * body = header + constants::kStateHeaderBytes;
      bool finite = true;
      for (size_t k = 0; k < constants::kJointCount; ++k) {
        const double degree = readLeDouble(
          body + constants::kStatePositionOffset + k * sizeof(double));
        const double degree_per_second = readLeDouble(
          body + constants::kStateVelocityOffset + k * sizeof(double));
        if (!std::isfinite(degree) || !std::isfinite(degree_per_second)) {
          finite = false;
          break;
        }
        latest.position[k] = degree * constants::kDegToRad;
        latest.velocity[k] = degree_per_second * constants::kDegToRad;
      }
      if (finite) {
        have_frame = true;
        offset += frame_size;
      } else {
        ++offset;
      }
    }
    if (offset > 0) {buffer.erase(buffer.begin(), buffer.begin() + offset);}
    if (have_frame) {
      const auto received = std::chrono::steady_clock::now();
      std::lock_guard lock(channel.mutex);
      channel.feedback = latest;
      channel.received = received;
      ++channel.sequence;
    }
  }
  if (failed) {
    channel.failed = true;
    RCLCPP_ERROR(logger_, "HY7 arm=%u state stream failed: %s", id, failure.c_str());
  }
}

bool HY7CommanderRos2::openServoChannel(unsigned id)
{
  const int fd = connectTcp(device_ip_, constants::kServoPort, constants::kConnectTimeout);
  if (fd < 0) {
    const int saved = errno;
    RCLCPP_ERROR(logger_, "HY7 arm=%u servo port %u connect failed: %s",
      id, static_cast<unsigned>(constants::kServoPort), std::strerror(saved));
    return check("ConnectServoPort", -saved);
  }
  servo_fds_[id] = fd;
  return true;
}

bool HY7CommanderRos2::waitForHighSpeedFeedback()
{
  const auto deadline = std::chrono::steady_clock::now() + constants::kStateStartupTimeout;
  for (;;) {
    const auto now = std::chrono::steady_clock::now();
    bool ready = true;
    for (const auto id : arms_) {
      auto & channel = state_channels_[id];
      if (channel.failed) {return check("state stream failed", -1);}
      std::lock_guard lock(channel.mutex);
      if (channel.sequence < constants::kStateStartupFrames) {ready = false; break;}
      if (now - channel.received > constants::kStateStaleTimeout) {ready = false; break;}
    }
    if (ready) {return true;}
    if (now >= deadline) {
      RCLCPP_ERROR(logger_, "HY7 high-speed state streams not ready within %ld ms",
        static_cast<long>(constants::kStateStartupTimeout.count()));
      return check("StateStreamsNotReady", -1);
    }
    std::this_thread::sleep_for(constants::kStateStartupPoll);
  }
}

bool HY7CommanderRos2::openHighSpeed()
{
  closeHighSpeed();
  for (const auto id : arms_) {
    if (!openStateChannel(id)) {closeHighSpeed(); return false;}
  }
  if (!waitForHighSpeedFeedback()) {closeHighSpeed(); return false;}
  for (const auto id : arms_) {
    if (!openServoChannel(id)) {closeHighSpeed(); return false;}
  }
  high_speed_open_ = true;
  return true;
}

void HY7CommanderRos2::closeHighSpeed()
{
  for (auto & channel : state_channels_) {
    channel.stop = true;
    if (channel.fd >= 0) {::shutdown(channel.fd, SHUT_RDWR);}
  }
  for (auto & channel : state_channels_) {
    if (channel.thread.joinable()) {channel.thread.join();}
  }
  for (auto & channel : state_channels_) {
    if (channel.fd >= 0) {
      ::close(channel.fd);
      channel.fd = -1;
    }
    channel.stop = false;
    channel.failed = false;
    std::lock_guard lock(channel.mutex);
    channel.feedback = {};
    channel.received = {};
    channel.sequence = 0;
  }
  for (auto & fd : servo_fds_) {
    if (fd >= 0) {
      ::close(fd);
      fd = -1;
    }
  }
  high_speed_open_ = false;
}

void HY7CommanderRos2::stopHighSpeed()
{
  bool sent = false;
  for (size_t i = 0; i < constants::kArmCount; ++i) {
    if (servo_fds_[i] < 0 || !started_[i]) {continue;}
    if (!sendAll(servo_fds_[i], stopServoCommand(static_cast<unsigned>(i)))) {
      RCLCPP_WARN(logger_, "HY7 arm=%zu StopServo send failed: %s", i, std::strerror(errno));
    } else {
      sent = true;
    }
  }
  if (sent) {std::this_thread::sleep_for(constants::kServoStopSettle);}
  closeHighSpeed();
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
  const bool accepted = check("GrpEnable", HRIF_GrpEnable(constants::kBoxId, 0));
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
  const bool accepted = check("GrpDisable", HRIF_GrpDisable(constants::kBoxId, 0));
  disable_pending_ = false;
  disable_failed_ = !accepted;
  if (!accepted) {return false;}
  if (!waitForFsm(static_cast<int>(Fsm::Disabled), std::chrono::seconds(30), fsm)) {
    disable_failed_ = true;
    return false;
  }
  return true;
}

bool HY7CommanderRos2::readFsmFor(unsigned id, int & fsm)
{
  const bool ok = check("ReadCurFSMFromCPS", HRIF_ReadCurFSMFromCPS(constants::kBoxId, id, fsm));
  if (ok) {last_fsm_ = fsm;}
  return ok;
}

bool HY7CommanderRos2::readFsm(int & fsm)
{
  return readFsmFor(0, fsm);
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

bool HY7CommanderRos2::startServo(unsigned id)
{
  if (servo_fds_[id] < 0) {return check("StartServo port not open", -1);}
  if (!sendAll(servo_fds_[id], startServoCommand(id))) {
    const int saved = errno;
    RCLCPP_ERROR(logger_, "HY7 arm=%u StartServo send failed: %s", id, std::strerror(saved));
    return check("StartServo high-speed send", -saved);
  }
  operation_ = "StartServo high-speed send";
  error_ = 0;
  return true;
}

bool HY7CommanderRos2::servoJ(unsigned id, const JointArray & target)
{
  if (servo_fds_[id] < 0) {return check("PushServoJ port not open", -1);}
  if (!sendAll(servo_fds_[id], pushServoJCommand(id, target))) {
    const int saved = errno;
    RCLCPP_ERROR(logger_, "HY7 arm=%u PushServoJ send failed: %s", id, std::strerror(saved));
    return check("PushServoJ high-speed send", -saved);
  }
  operation_ = "PushServoJ high-speed send";
  error_ = 0;
  return true;
}

bool HY7CommanderRos2::waitForServoStart()
{
  const auto deadline = std::chrono::steady_clock::now() + constants::kServoStartTimeout;
  for (;;) {
    bool moving = true;
    for (const auto id : arms_) {
      int fsm = -1;
      if (!readFsmFor(id, fsm)) {return false;}
      if (fsm != static_cast<int>(Fsm::Moving)) {moving = false;}
    }
    if (moving) {return true;}
    if (std::chrono::steady_clock::now() >= deadline) {
      RCLCPP_ERROR(logger_, "HY7 did not reach ServoJ FSM %d; last FSM=%d",
        static_cast<int>(Fsm::Moving), last_fsm_);
      return check("StartServo FSM timeout", -1);
    }
    if (!push(true)) {return false;}
    std::this_thread::sleep_for(constants::kServoStartPoll);
  }
}

HY7CommanderRos2::StopResult HY7CommanderRos2::stop()
{
  active_ = false;
  StopResult result;
  {
    std::lock_guard lock(primary_mutex_);
    stopHighSpeed();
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
    const int rc = HRIF_GrpStop(constants::kBoxId, id);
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
      j.command_lower = lower[k] + constants::kCommandLimitMargin;
      j.command_upper = upper[k] - constants::kCommandLimitMargin;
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
      if (!sdkOk("GrpReset", HRIF_GrpReset(constants::kBoxId, 0))) {return false;}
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
          ok = sdkOk("Connect2Box", HRIF_Connect2Box(constants::kBoxId));
          break;
        case Fsm::Blackout:
          if (!checkSafetyInputs(fsm)) {return false;}
          RCLCPP_INFO(logger_, "HY7 robot body is powered off (FSM=7); powering on");
          ok = sdkOk("Electrify", HRIF_Electrify(constants::kBoxId));
          break;
        case Fsm::ControllerDisconnected:
          if (!checkSafetyInputs(fsm)) {return false;}
          RCLCPP_INFO(logger_, "HY7 controller is not initialized (FSM=14); initializing");
          ok = sdkOk("Connect2Controller", HRIF_Connect2Controller(constants::kBoxId));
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
    HRIF_ReadEmergencyInfo(constants::kBoxId, 0, estop_error, esto, safeguard_error, guard))) {return reportError(0);}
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
    const bool ok = high_speed_open_ ?
      readStreamJoints(id, feedback_[id], export_velocity_) :
      readJoints(id, feedback_[id], export_velocity_);
    if (!ok) {return reportError(id);}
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

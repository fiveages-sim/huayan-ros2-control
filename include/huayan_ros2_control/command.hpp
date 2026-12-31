#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>

#include "huayan_ros2_control/constants.hpp"
#include "huayan_ros2_control/impedance.hpp"

namespace huayan_ros2_control
{
class HuayanHardware;

struct ArmFeedback
{
  JointArray position {}, velocity {};
};

enum class Fsm : int
{
  BoxDisconnected = 2,
  EmergencyStopped = 5,
  Blackout = 7,
  SafetyIoError = 10,
  Safeguarding = 12,
  ControllerDisconnected = 14,
  ControllerVersionError = 16,
  EtherCatError = 17,
  OutsideSafeSpace = 20,
  CollisionStop = 21,
  RobotError = 22,
  Disabled = 24,
  Moving = 25,
  LongJogMoving = 26,
  FreeDrive = 31,
  Paused = 32,
  Standby = 33,
  ProgramRunning = 34,
  ProgramHeld = 36,
  ProgramStopped = 38,
  PluginDisconnected = 39,
  PluginError = 40,
  LoadIdentify = 41,
  LowTemperature = 43,
  ForceFreeDrive = 46,
  SafeMoveError = 52,
};

class Hy7Commander
{
public:
  Hy7Commander();
  ~Hy7Commander();
  friend class HuayanHardware;

private:
  struct Joint
  {
    std::string pos, vel;
    double lower = 0, upper = 0;  // Controller-reported range, used for startup checks.
    double command_lower = 0, command_upper = 0;  // Controller range plus kCommandLimitMargin.
    hardware_interface::StateInterface::SharedPtr position_handle {}, velocity_handle {};
    hardware_interface::CommandInterface::SharedPtr command_handle {};
    double q = 0;
  };
  enum class StopResult {Accepted, SecondStateRejection, Failed};
  using Feedback = std::array<ArmFeedback, constants::kArmCount>;  // Indexed by cabinet arm ID.
  using Targets = std::array<JointArray, constants::kArmCount>;   // Indexed by configured arm order.

  struct StateChannel
  {
    int fd = -1;
    std::thread thread;
    std::atomic<bool> stop {false};
    std::atomic<bool> failed {false};
    std::mutex mutex;
    ArmFeedback feedback {};
    std::chrono::steady_clock::time_point received {};
    std::uint64_t sequence = 0;
  };

  bool open();
  bool disconnect();
  bool check(const char * operation, int code);
  bool reportError(unsigned id);
  bool checkModel(unsigned id);
  bool readJointRange(unsigned id, JointArray & lower, JointArray & upper);
  bool readJoints(unsigned id, ArmFeedback & feedback, bool read_velocity);
  bool readStreamJoints(unsigned id, ArmFeedback & feedback, bool read_velocity);
  bool openStateChannel(unsigned id);
  bool openServoChannel(unsigned id);
  bool openHighSpeed();
  bool waitForHighSpeedFeedback();
  void stopHighSpeed();
  void closeHighSpeed();
  void stateLoop(unsigned id);
  bool readFsm(int & fsm);
  bool readFsmFor(unsigned id, int & fsm);
  bool waitForFsm(int target, std::chrono::milliseconds timeout, int & fsm);
  bool enableOnce();
  bool finishEnable();
  bool prepareController();
  bool checkSafetyInputs(int fsm);
  bool loadJointLimits();
  bool checkStartupPose() const;
  bool snapshot();
  bool collectTargets(Targets & target, bool first);
  bool push(bool first);
  bool startServo(unsigned id);
  bool waitForServoStart();
  bool servoJ(unsigned id, const JointArray & target);
  StopResult stop();
  StopResult requestStops();
  bool finishSession();
  bool closeSession();
  bool startImpedance();
  bool stopImpedance();
  hardware_interface::return_type fail(const char * why);

  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  bool connected_ = false;
  const char * operation_ = "";
  int error_ = 0;
  int last_fsm_ = -1;
  bool disable_pending_ = false, disable_failed_ = false;
  bool second_stop_pending_ = false;
  std::string device_ip_;
  std::vector<unsigned> arms_;
  std::vector<Joint> joints_;
  Feedback feedback_ {};
  std::mutex primary_mutex_;
  std::atomic<bool> fault_ {false};
  std::atomic<bool> active_ {false};
  bool export_velocity_ = true;
  bool high_speed_open_ = false;
  std::array<StateChannel, constants::kArmCount> state_channels_;
  std::array<bool, constants::kArmCount> started_ {};
  std::array<int, constants::kArmCount> servo_fds_ {};
  ArmControlConfig arm_control_config_;
  ImpedanceClient impedance_;
};
}  // namespace huayan_ros2_control

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>

namespace huayan_ros2_control
{
class HuayanHardware;
using JointArray = std::array<double, 7>;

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

class HY7CommanderRos2
{
public:
  HY7CommanderRos2();
  ~HY7CommanderRos2();
  friend class HuayanHardware;

private:
  struct Joint
  {
    std::string pos, vel;
    double lower = 0, upper = 0;  // Controller-reported range, used for startup checks.
    double command_lower = 0, command_upper = 0;  // Controller range shrunk by 3 degrees per side.
    hardware_interface::StateInterface::SharedPtr position_handle {}, velocity_handle {};
    hardware_interface::CommandInterface::SharedPtr command_handle {};
    double q = 0;
  };
  enum class StopResult {Accepted, SecondStateRejection, Failed};
  using Feedback = std::array<ArmFeedback, 2>;  // Indexed by cabinet arm ID.
  using Targets = std::array<JointArray, 2>;   // Indexed by configured arm order.

  bool open();
  bool disconnect();
  bool check(const char * operation, int code);
  bool reportError(unsigned id);
  bool checkModel(unsigned id);
  bool readJointRange(unsigned id, JointArray & lower, JointArray & upper);
  bool readJoints(unsigned id, ArmFeedback & feedback, bool read_velocity);
  bool readFsm(int & fsm);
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
  bool startServo(unsigned id, double cycle_s);
  bool servoJ(unsigned id, const JointArray & target);
  StopResult stop();
  StopResult requestStops();
  bool finishSession();
  bool closeSession();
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
  std::chrono::duration<double> cycle_ {};
  std::array<bool, 2> started_ {};
};
}  // namespace huayan_ros2_control

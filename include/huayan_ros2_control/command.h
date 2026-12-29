#pragma once

#include <array>
#include <string>
#include <vector>

namespace huayan_ros2_control
{
  constexpr double rad = 3.141592653589793 / 180.0;
  using JointArray = std::array < double, 7 >;

  struct ArmFeedback
  {
    JointArray position {}, velocity {};
    int fsm = -1;
    int brake = -1;
    bool ready = false, moving = false, safe = false, disabled = false;
  };

  struct MotionLimits
  {
    double velocity, acceleration, jerk;
  };

  // HRIF connections are process-global. Only the primary session has motion methods.
  class HY7FeedbackSession
  {
public:
    enum class Channel {Primary, Secondary};
    explicit HY7FeedbackSession(Channel channel) : box_(channel == Channel::Primary ? 0u : 1u) {}
    HY7FeedbackSession(const HY7FeedbackSession &) = delete;
    HY7FeedbackSession & operator=(const HY7FeedbackSession &) = delete;
    ~HY7FeedbackSession();

    bool init(const std::string & host);
    bool isConnected() const {return connected_;}
    bool checkModel(unsigned id);
    bool readStatus(unsigned id, ArmFeedback & feedback);
    bool readJoints(unsigned id, ArmFeedback & feedback, bool read_velocity);
    bool getCurrentJointStatus(unsigned id, ArmFeedback & feedback, bool read_velocity = true);
    bool disconnect();
    const char * operation() const {return operation_;}
    int error() const {return error_;}

protected:
    bool check(const char * operation, int code);

private:
    const unsigned box_;
    int lock_fd_ = -1;
    bool connected_ = false;
    const char * operation_ = "";
    int error_ = 0;
  };

  class HY7CommanderRos2 final : public HY7FeedbackSession
  {
public:
    HY7CommanderRos2() : HY7FeedbackSession(Channel::Primary) {}
    bool checkLimits(
      unsigned id, const JointArray & lower, const JointArray & upper,
      const MotionLimits & limits);
    bool preflightEnable(std::array<ArmFeedback, 2> & feedback);
    bool enableOnce();
    bool finishEnable();
    bool ownsEnable() const {return disable_pending_;}
    bool disableFailed() const {return disable_failed_;}
    bool waitForServo(const std::vector<unsigned> & arms);
    bool startServo(unsigned id, double cycle_s);
    bool servoJ(unsigned id, const JointArray & target);
    int stop(unsigned id);

private:
    enum class Phase {Enabling, Stopping, Disabling};
    int waitForState(Phase phase);
    enum class EnableAction {None, Enable, Adopt};
    EnableAction prepared_ = EnableAction::None;
    bool enable_attempted_ = false, disable_pending_ = false, disable_failed_ = false;
  };
}  // namespace huayan_ros2_control

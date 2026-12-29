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
  };

  // HRIF connections are process-global. The feedback session provides read-only helpers.
  class HY7FeedbackSession
  {
public:
    HY7FeedbackSession() = default;
    HY7FeedbackSession(const HY7FeedbackSession &) = delete;
    HY7FeedbackSession & operator=(const HY7FeedbackSession &) = delete;
    ~HY7FeedbackSession();

    bool init(const std::string & device_ip);
    bool isConnected() const {return connected_;}
    bool checkModel(unsigned id);
    bool readJoints(unsigned id, ArmFeedback & feedback, bool read_velocity);
    bool disconnect();
    const char * operation() const {return operation_;}
    int error() const {return error_;}

protected:
    bool check(const char * operation, int code);

private:
    const unsigned box_ = 0;
    int lock_fd_ = -1;
    bool connected_ = false;
    const char * operation_ = "";
    int error_ = 0;
  };

  class HY7CommanderRos2 final : public HY7FeedbackSession
  {
public:
    bool readJointRange(unsigned id, JointArray & lower, JointArray & upper);
    bool enableOnce();
    bool finishEnable();
    bool ownsEnable() const {return disable_pending_;}
    bool disableFailed() const {return disable_failed_;}
    bool startServo(unsigned id, double cycle_s);
    bool servoJ(unsigned id, const JointArray & target);
    int stop(unsigned id);

private:
    bool disable_pending_ = false, disable_failed_ = false;
  };
}  // namespace huayan_ros2_control

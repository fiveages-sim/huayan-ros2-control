#pragma once

#include <chrono>
#include <cstdint>
#include <string>

namespace huayan_ros2_control
{
// Minimal client for the cabinet's comma-separated ASCII IF protocol. It is used for
// commands that are not yet wrapped by the vendor HR_Pro SDK (impedance configuration,
// labels, gains and Start/StopJointForceControlMode).
class RawIfClient
{
public:
  RawIfClient() = default;
  ~RawIfClient();
  RawIfClient(const RawIfClient &) = delete;
  RawIfClient & operator=(const RawIfClient &) = delete;

  // Open one TCP connection to the controller IF port. timeout applies to connect.
  bool connect(
    const std::string & host, std::uint16_t port, std::chrono::milliseconds timeout,
    std::string & error);

  // Send one command ending in ';' and wait for the matching ';'-terminated reply within
  // timeout. Returns false if the transport fails or the controller replies with Fail.
  // On a controller rejection the connection stays usable so the caller can still send a
  // Stop command; transport/protocol failures close the connection.
  bool execute(
    const std::string & command, std::string & reply, std::chrono::milliseconds timeout,
    std::string & error);

  void close();
  bool connected() const noexcept {return fd_ >= 0;}

private:
  int fd_ = -1;
  std::string receive_buffer_;
};
}  // namespace huayan_ros2_control

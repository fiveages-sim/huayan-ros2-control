#pragma once

#include <chrono>
#include <cstdint>
#include <string>

namespace huayan_ros2_control
{
// Connect a blocking TCP socket with an overall connection timeout. Returns -1 and sets errno
// on failure. TCP_NODELAY is enabled for the small command/state messages used by the cabinet.
int connectTcp(
  const std::string & host, std::uint16_t port, std::chrono::milliseconds timeout);

// Switch a socket to non-blocking mode.
bool setNonBlocking(int fd);

// Send all bytes, retrying short writes and EINTR. Returns false and sets errno on failure.
bool sendAll(int fd, const std::string & data);
}  // namespace huayan_ros2_control

#include "huayan_ros2_control/raw_if_client.hpp"

#include <cerrno>
#include <chrono>
#include <cctype>
#include <cstring>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <vector>
#include <unistd.h>

#include "huayan_ros2_control/tcp_socket.hpp"

namespace huayan_ros2_control
{
namespace
{
std::string trim(std::string text)
{
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {return {};}
  const auto last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}

std::vector<std::string> splitFields(const std::string & text)
{
  std::vector<std::string> fields;
  std::string field;
  std::istringstream stream(text);
  while (std::getline(stream, field, ',')) {fields.push_back(trim(field));}
  if (!text.empty() && text.back() == ',') {fields.emplace_back();}
  return fields;
}
}  // namespace

RawIfClient::~RawIfClient()
{
  close();
}

bool RawIfClient::connect(
  const std::string & host, std::uint16_t port, std::chrono::milliseconds timeout,
  std::string & error)
{
  close();
  if (host.empty()) {
    error = "empty controller IP";
    return false;
  }
  fd_ = connectTcp(host, port, timeout);
  if (fd_ < 0) {
    error = "connect " + host + ":" + std::to_string(port) + " failed: " +
      std::strerror(errno);
    return false;
  }
  receive_buffer_.clear();
  return true;
}

bool RawIfClient::execute(
  const std::string & command, std::string & reply, std::chrono::milliseconds timeout,
  std::string & error)
{
  error.clear();
  reply.clear();
  if (fd_ < 0) {
    error = "IF connection is not open";
    return false;
  }
  if (command.empty() || command.back() != ';' ||
    command.find('\n') != std::string::npos || command.find('\r') != std::string::npos)
  {
    error = "invalid IF command framing";
    return false;
  }
  if (!sendAll(fd_, command)) {
    error = "send failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }

  const auto deadline = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    const auto terminator = receive_buffer_.find(';');
    if (terminator != std::string::npos) {
      reply = trim(receive_buffer_.substr(0, terminator));
      receive_buffer_.erase(0, terminator + 1);
      break;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      error = "timeout waiting for IF reply";
      close();
      return false;
    }
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
    pollfd polled {fd_, POLLIN, 0};
    int ready = 0;
    do {
      ready = ::poll(&polled, 1, static_cast<int>(remaining.count()));
    } while (ready < 0 && errno == EINTR);
    if (ready < 0) {
      error = "poll failed: " + std::string(std::strerror(errno));
      close();
      return false;
    }
    if (ready == 0) {
      error = "timeout waiting for IF reply";
      close();
      return false;
    }
    char chunk[512];
    const ssize_t count = ::recv(fd_, chunk, sizeof(chunk), 0);
    if (count > 0) {
      receive_buffer_.append(chunk, static_cast<std::size_t>(count));
      if (receive_buffer_.size() > 8192) {
        error = "IF reply exceeds 8192 bytes";
        close();
        return false;
      }
    } else if (count == 0) {
      error = "IF connection closed by controller";
      close();
      return false;
    } else if (errno != EINTR) {
      error = "recv failed: " + std::string(std::strerror(errno));
      close();
      return false;
    }
  }

  const auto comma = command.find(',');
  const std::string command_name = command.substr(0, comma);
  const auto fields = splitFields(reply);
  if (fields.size() < 2 || fields[0] != command_name) {
    error = "unexpected IF reply: " + reply;
    close();
    return false;
  }
  if (fields[1] == "OK") {return true;}
  error = "command rejected: " + reply;
  return false;
}

void RawIfClient::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  receive_buffer_.clear();
}
}  // namespace huayan_ros2_control

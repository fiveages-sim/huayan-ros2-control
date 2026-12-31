#include "huayan_ros2_control/tcp_socket.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace huayan_ros2_control
{
int connectTcp(
  const std::string & host, std::uint16_t port, std::chrono::milliseconds timeout)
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

bool setNonBlocking(int fd)
{
  const int flags = ::fcntl(fd, F_GETFL, 0);
  return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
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
}  // namespace huayan_ros2_control

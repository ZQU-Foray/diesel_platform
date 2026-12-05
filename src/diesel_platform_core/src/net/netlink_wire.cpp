#include "netlink_wire.hpp"

#include <linux/netlink.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <vector>

namespace diesel::platform::net::detail {
namespace {

/// poll(2) 切片（毫秒）：只用于复查超时，不改变收流节奏。
constexpr int kPollSliceMs = 50;
/// EINTR 时最多重试 16 次，避免信号风暴下空转。
constexpr int kEintrRetries = 16;

} // namespace

Result<void> map_errno(int error, const std::string &what) {
  ErrorCode code = ErrorCode::kInternal;
  switch (error) {
  case EPERM:
  case EACCES:
    code = ErrorCode::kPermissionDenied;
    break;
  case ENODEV:
  case ENXIO:
    code = ErrorCode::kDeviceNotFound;
    break;
  case EADDRINUSE:
  case EEXIST:
    code = ErrorCode::kAlreadyOpen;
    break;
  case EINVAL:
    code = ErrorCode::kInvalidArgument;
    break;
  default:
    break;
  }
  return Error{code, what + ": " + std::strerror(error)};
}

void fill_request_header(nlmsghdr &header, std::uint16_t type,
                         std::uint16_t flags, std::uint32_t seq) {
  header.nlmsg_len = 0; // 调用方填完属性后回填
  header.nlmsg_type = type;
  header.nlmsg_flags =
      static_cast<std::uint16_t>(flags | NLM_F_REQUEST | NLM_F_ACK);
  header.nlmsg_seq = seq;
  header.nlmsg_pid = 0; // 由内核按请求来源回填；发送方不填
}

Result<void> await_netlink_ack(
    std::uint32_t seq,
    const std::function<ssize_t(void *, std::size_t)> &receive,
    const std::function<std::chrono::steady_clock::time_point()> &now,
    std::chrono::steady_clock::time_point deadline) {
  std::vector<char> buffer(kNetlinkReadBuffer);
  for (;;) {
    if (now() >= deadline) {
      return Error{ErrorCode::kTimeout,
                   "等待 netlink 应答超时（seq " + std::to_string(seq) + "）"};
    }
    const ssize_t received = receive(buffer.data(), buffer.size());
    if (received < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        continue; // 非阻塞模式下没有新数据，回到顶部复查超时
      }
      return map_errno(errno, "接收 netlink 应答");
    }
    if (received == 0) {
      return Error{ErrorCode::kInternal, "netlink socket 意外关闭"};
    }
    // NLMSG_NEXT 会就地递减长度，因此需要非 const 的游标。
    int remaining = static_cast<int>(received);
    for (auto *message = reinterpret_cast<nlmsghdr *>(buffer.data());
         NLMSG_OK(message, remaining);
         message = NLMSG_NEXT(message, remaining)) {
      // 只认本请求的回包：seq 必须一致；单播应答的 nlmsg_pid 由内核置 0。
      if (message->nlmsg_seq != seq) {
        continue;
      }
      if (message->nlmsg_type == NLMSG_ERROR) {
        if (message->nlmsg_len < NLMSG_LENGTH(sizeof(nlmsgerr))) {
          return Error{ErrorCode::kInternal, "netlink ACK 长度不足"};
        }
        const auto *error =
            reinterpret_cast<const nlmsgerr *>(NLMSG_DATA(message));
        // ACK 里 nlmsg_pid 是出错请求的发送方端口，必须是我们自己。
        return error->error == 0 ? Result<void>()
                                 : map_errno(-error->error, "netlink 操作");
      }
      if (message->nlmsg_type == NLMSG_DONE) {
        return Result<void>();
      }
    }
    // 与本请求无关的报文（多播、旧 seq）整块丢弃后继续等。
  }
}

Result<void> send_and_await_ack(int fd, std::vector<char> &request,
                                std::uint32_t port_id,
                                const std::string &what) {
  auto *header = reinterpret_cast<nlmsghdr *>(request.data());
  sockaddr_nl kernel{};
  kernel.nl_family = AF_NETLINK;
  ssize_t sent = -1;
  for (int attempt = 0; attempt < kEintrRetries; ++attempt) {
    sent =
        ::sendto(fd, request.data(), request.size(), 0,
                 reinterpret_cast<const sockaddr *>(&kernel), sizeof(kernel));
    if (sent >= 0 || errno != EINTR) {
      break;
    }
  }
  if (sent < 0) {
    return map_errno(errno, what);
  }
  if (static_cast<std::size_t>(sent) != request.size()) {
    return Error{ErrorCode::kInternal, what + ": netlink 请求只发出 " +
                                           std::to_string(sent) + " 字节"};
  }

  const auto deadline = std::chrono::steady_clock::now() + kNetlinkTimeout;
  const auto receive = [fd, port_id](void *buffer,
                                     std::size_t size) -> ssize_t {
    for (;;) {
      pollfd ready{fd, POLLIN, 0};
      const int waited = ::poll(&ready, 1, kPollSliceMs);
      if (waited < 0) {
        if (errno == EINTR) {
          continue;
        }
        return -1;
      }
      if (waited == 0) {
        errno = EAGAIN; // 让调用方回到循环顶部复查超时
        return -1;
      }
      sockaddr_nl source{};
      socklen_t length = sizeof(source);
      const ssize_t got = ::recvfrom(
          fd, buffer, size, 0, reinterpret_cast<sockaddr *>(&source), &length);
      if (got < 0) {
        if (errno == EINTR || errno == EAGAIN) {
          continue;
        }
        return -1;
      }
      if (source.nl_pid != 0) {
        // 非内核单播源（伪造/异常）直接丢弃，不计入本请求。
        errno = EAGAIN;
        return -1;
      }
      return got;
    }
  };
  const auto now = []() { return std::chrono::steady_clock::now(); };
  return await_netlink_ack(header->nlmsg_seq, receive, now, deadline);
}

} // namespace diesel::platform::net::detail
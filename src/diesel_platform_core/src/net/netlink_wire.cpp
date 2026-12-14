#include "netlink_wire.hpp"

#include <linux/netlink.h>
#include <linux/rtnetlink.h>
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

/// 各 rtnetlink 报文的固定结构体长度（紧随 nlmsghdr 之后）。
/// 来源：linux/rtnetlink.h 的结构体定义；iproute2 的 lib/libnetlink.c 里属性链
/// 一律从 `NLMSG_PAYLOAD(n, sizeof(struct <x>msg))` 开始，口径与此一致。
std::size_t fixed_payload_length(std::uint16_t type) {
    switch (type) {
    case RTM_NEWLINK:
    case RTM_DELLINK:
    case RTM_SETLINK:
        return sizeof(ifinfomsg);
    case RTM_NEWADDR:
    case RTM_DELADDR:
    case RTM_GETADDR:
        return sizeof(ifaddrmsg);
    case RTM_NEWROUTE:
    case RTM_DELROUTE:
        return sizeof(rtmsg);
    default:
        // 未列举的类型按「没有固定结构体」处理：只做长度与自身一致性校验，
        // 不会因为不认识某个新类型而拒绝原本合法的报文。
        return 0;
    }
}

/// 判断偏移 `offset` 处是否还能读出一个完整的 nlmsghdr 头。
/// 注意这里**只**检查头是否可读，不检查 `nlmsg_len <= remaining`：
/// 长度越界要交给 `valid_message_length` 明确报错，否则畸形报文会被静默跳过，
/// 上层只能看到超时（旧实现的症状）。
bool header_readable(std::size_t received, std::size_t offset) {
    return offset + sizeof(nlmsghdr) <= received;
}

} // namespace

Result<void> map_errno(int error, const std::string& what) {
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

void fill_request_header(nlmsghdr& header, std::uint16_t type, std::uint16_t flags,
                         std::uint32_t seq) {
    header.nlmsg_len = 0; // 调用方填完属性后回填
    header.nlmsg_type = type;
    header.nlmsg_flags = static_cast<std::uint16_t>(flags | NLM_F_REQUEST | NLM_F_ACK);
    header.nlmsg_seq = seq;
    header.nlmsg_pid = 0; // 由内核按请求来源回填；发送方不填
}

bool valid_message_length(const nlmsghdr* message, std::size_t remaining) {
    if (message->nlmsg_len < sizeof(nlmsghdr)) {
        return false; // 连头都不完整
    }
    const std::size_t declared = message->nlmsg_len;
    if (declared > remaining) {
        return false; // 声明的长度超出本批真正读到的字节
    }
    if (message->nlmsg_type == NLMSG_ERROR && declared < NLMSG_LENGTH(sizeof(nlmsgerr))) {
        return false; // 类型说自己是 ACK，长度却装不下 nlmsgerr
    }
    if (message->nlmsg_type == NLMSG_DONE || message->nlmsg_type < NLMSG_MIN_TYPE) {
        return true; // 控制类报文没有属性链
    }
    // 固定头 + 报文自身的结构体（ifinfomsg 等）之后才是属性链；用错起点会把
    // 结构体本身当成 rtattr 头解析，从而误判合法报文。
    const std::size_t body = NLMSG_HDRLEN + fixed_payload_length(message->nlmsg_type);
    if (declared < body) {
        return false; // 长度连固定结构体都装不下
    }
    std::size_t offset = body;
    while (offset < declared) {
        if (declared - offset < sizeof(rtattr)) {
            return false; // 属性头踩到报文边界
        }
        // 属性头按字节取，避免未对齐访问。
        rtattr attr{};
        std::memcpy(&attr, reinterpret_cast<const char*>(message) + offset, sizeof(attr));
        if (attr.rta_len < sizeof(rtattr) || attr.rta_len > declared - offset) {
            return false; // 属性自身越界，或嵌套所需的字节不足
        }
        offset += NLMSG_ALIGN(attr.rta_len);
    }
    return true;
}

Result<void> await_netlink_ack(std::uint32_t seq,
                               const std::function<ssize_t(void*, std::size_t)>& receive,
                               const std::function<std::chrono::steady_clock::time_point()>& now,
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
        // 手写游标而不是 NLMSG_NEXT(message, remaining)：后者在同一个表达式里
        // 既改 remaining 又用它算新地址，读 remaining 与算新地址之间没有顺序保证，
        // 一旦先算新地址，后续报文就会按错误的剩余长度判定而整块漏读。
        std::size_t offset = 0;
        while (header_readable(static_cast<std::size_t>(received), offset)) {
            auto* message = reinterpret_cast<nlmsghdr*>(buffer.data() + offset);
            const std::size_t remaining = static_cast<std::size_t>(received) - offset;
            // 批内每条报文都先校验长度（与 seq 是否匹配无关）：畸形报文会让游标
            // 按伪造长度前进，后面的报文全部错位。
            if (!valid_message_length(message, remaining)) {
                return Error{ErrorCode::kInternal, "netlink 应答报文长度越界"};
            }
            // 只认本请求的回包：seq 必须一致；单播应答的 nlmsg_pid 由内核置 0。
            if (message->nlmsg_seq == seq) {
                if (message->nlmsg_type == NLMSG_ERROR) {
                    const auto* error = reinterpret_cast<const nlmsgerr*>(NLMSG_DATA(message));
                    // ACK 里 nlmsg_pid 是出错请求的发送方端口，必须是我们自己。
                    return error->error == 0 ? Result<void>()
                                             : map_errno(-error->error, "netlink 操作");
                }
                if (message->nlmsg_type == NLMSG_DONE) {
                    return Result<void>();
                }
            }
            // 已校验 nlmsg_len ∈ [hdr, remaining]，对齐后步长至少为 hdr。
            offset += NLMSG_ALIGN(message->nlmsg_len);
        }
        // 与本请求无关的报文（多播、旧 seq）整块丢弃后继续等。
    }
}

Result<void> send_and_await_ack(int fd, std::vector<char>& request, std::uint32_t port_id,
                                const std::string& what) {
    auto* header = reinterpret_cast<nlmsghdr*>(request.data());
    sockaddr_nl kernel{};
    kernel.nl_family = AF_NETLINK;
    ssize_t sent = -1;
    for (int attempt = 0; attempt < kEintrRetries; ++attempt) {
        sent = ::sendto(fd, request.data(), request.size(), 0,
                        reinterpret_cast<const sockaddr*>(&kernel), sizeof(kernel));
        if (sent >= 0 || errno != EINTR) {
            break;
        }
    }
    if (sent < 0) {
        return map_errno(errno, what);
    }
    if (static_cast<std::size_t>(sent) != request.size()) {
        return Error{ErrorCode::kInternal,
                     what + ": netlink 请求只发出 " + std::to_string(sent) + " 字节"};
    }

    const auto deadline = std::chrono::steady_clock::now() + kNetlinkTimeout;
    const auto receive = [fd, port_id](void* buffer, std::size_t size) -> ssize_t {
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
            const ssize_t got =
                ::recvfrom(fd, buffer, size, 0, reinterpret_cast<sockaddr*>(&source), &length);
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
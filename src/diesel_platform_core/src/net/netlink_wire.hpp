#pragma once

/// @file netlink_wire.hpp
/// @brief rtnetlink 收发与报文构造的内部实现（非公共头，仅供 src/net
/// 与单测使用）。
///
/// 与内核的交互只有「发一条请求、收到与它 seq/pid 匹配的 ACK/DONE」一种形态，
/// 关键不变量：
/// - socket 显式 `bind` 到 `nl_pid = 内核分配的端口`（`getsockname` 回填）与
///   `nl_groups = 0`（只收单播），不需要的东西一律不收；
/// - 每条请求带单调递增的 `nlmsg_seq`；回包必须 `nlmsg_seq` 与当前请求一致、
///   且 `nlmsg_pid` 为 0（内核单播源的约定）才算数，其余丢弃；
/// - 回复按 `recv` 分批收齐直到 `NLMSG_DONE` 或 `NLMSG_ERROR`
/// ACK，不假定一次收完
///   （旧实现单次 8 KiB `recv` 后忽略剩余）；
/// - 等待最多 `timeout`，超时返回 `kTimeout`（常发生在回环口探测阻塞时）。

#include <chrono>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "diesel/platform/result/result.hpp"

struct nlmsghdr;

namespace diesel::platform::net::detail {

/// 单条 netlink 请求的等待上限；回环口探测阻塞时内核可能一直不回包。
inline constexpr std::chrono::milliseconds kNetlinkTimeout{2000};
/// 单次 `recv` 缓冲（字节）；一次读不完就继续读，直到 DONE/ACK。
constexpr std::size_t kNetlinkReadBuffer = 65536;

/// 一条已发出的请求：内核必须原样回显的 seq/pid 以及请求报文类型。
struct NetlinkRequestExpectation {
  std::uint16_t type = 0;    ///< 请求的 `nlmsg_type`（如 RTM_NEWLINK）
  std::uint32_t seq = 0;     ///< 请求的 `nlmsg_seq`
  std::uint32_t port_id = 0; ///< 本地 `nl_pid`（bind 后 `getsockname` 回填）
};

/// errno →
/// `ErrorCode`：EPERM/EACCES→kPermissionDenied、ENODEV/ENXIO→kDeviceNotFound、
/// EADDRINUSE/EEXIST→kAlreadyOpen、EINVAL→kInvalidArgument，其余 kInternal。
Result<void> map_errno(int error, const std::string &what);

/// 构造一条带 `NLM_F_ACK` 的请求头。
void fill_request_header(nlmsghdr &header, std::uint16_t type,
                         std::uint16_t flags, std::uint32_t seq);

/**
 * @brief 等待一条请求的最终应答。
 * @param receive 读一块数据到 buffer，返回字节数；<0 时 errno 有效。
 * @param now 当前时间（单测注入假时钟）。
 * @param deadline 等待截止时间。
 * @return 成功（ACK 且 error=0 / NLMSG_DONE）；内核回报错误映射后的 `Error`；
 *         超时 `kTimeout`；连接由 `kInternal`。
 */
Result<void> await_netlink_ack(
    std::uint32_t seq,
    const std::function<ssize_t(void *buffer, std::size_t size)> &receive,
    const std::function<std::chrono::steady_clock::time_point()> &now,
    std::chrono::steady_clock::time_point deadline);

/// 同上，真实 socket 版本（poll + recv），等待 `kNetlinkTimeout`。
Result<void> send_and_await_ack(int fd, std::vector<char> &request,
                                std::uint32_t port_id, const std::string &what);

} // namespace diesel::platform::net::detail
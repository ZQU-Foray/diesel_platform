#include <gtest/gtest.h>

#include <cstring>
#include <vector>

#include <linux/netlink.h>
#include <linux/rtnetlink.h>

#include "net/netlink_wire.hpp"

namespace diesel::platform::net::detail {
namespace {

using Clock = std::chrono::steady_clock;
constexpr std::uint32_t kSeq = 7;
constexpr std::uint32_t kPort = 4242;

/// 把一条 nlmsghdr 追加到缓冲区（按 NLMSG_ALIGN 对齐）。
void append_message(std::vector<char> &buffer, std::uint32_t seq,
                    std::uint16_t type, int error, std::uint32_t pid) {
  const std::size_t offset = buffer.size();
  const std::size_t payload =
      type == NLMSG_ERROR ? NLMSG_LENGTH(sizeof(nlmsgerr)) : NLMSG_HDRLEN;
  buffer.resize(offset + payload, 0);
  auto *header = reinterpret_cast<nlmsghdr *>(buffer.data() + offset);
  header->nlmsg_len = static_cast<std::uint32_t>(payload);
  header->nlmsg_type = type;
  header->nlmsg_flags = 0;
  header->nlmsg_seq = seq;
  header->nlmsg_pid = pid;
  if (type == NLMSG_ERROR) {
    auto *body = reinterpret_cast<nlmsgerr *>(NLMSG_DATA(header));
    body->error = error;
    body->msg.nlmsg_seq = seq;
    body->msg.nlmsg_pid = pid;
  }
}

/// 假 socket：每次 receive() 弹出一批编码片段，用完后报 EAGAIN。
class FakeKernel {
public:
  FakeKernel(std::initializer_list<std::vector<char>> batches)
      : batches_(batches) {}

  ssize_t receive(void *buffer, std::size_t size) {
    receivers += 1;
    if (next_ >= batches_.size()) {
      errno = EAGAIN;
      return -1;
    }
    const auto &batch = batches_[next_++];
    if (batch.size() > size) {
      ADD_FAILURE() << "测试批次超过单次读取缓冲";
      return -1;
    }
    std::memcpy(buffer, batch.data(), batch.size());
    return static_cast<ssize_t>(batch.size());
  }

  std::function<ssize_t(void *, std::size_t)> receiver() {
    return [this](void *buffer, std::size_t size) {
      return receive(buffer, size);
    };
  }

  /// 假时钟：每次询问前进 100 ms。
  std::function<Clock::time_point()> clock() {
    return [this]() {
      ticks += 1;
      return start + std::chrono::milliseconds(100) * ticks;
    };
  }

  int receivers = 0;
  int ticks = 0;
  Clock::time_point start = Clock::now();

private:
  std::vector<std::vector<char>> batches_;
  std::size_t next_ = 0;
};

std::vector<char> ack(std::uint32_t seq, int error) {
  std::vector<char> batch;
  append_message(batch, seq, NLMSG_ERROR, error, kPort);
  return batch;
}

TEST(NetlinkWireTest, AcceptsMatchingAck) {
  FakeKernel kernel{ack(kSeq, 0)};
  const auto result = await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
                                        Clock::now() + std::chrono::seconds(1));
  EXPECT_TRUE(result.ok());
}

TEST(NetlinkWireTest, IgnoresAckWithForeignSeq) {
  // 旧请求（seq = kSeq - 1）的迟到 ACK 必须被丢弃，否则会误判本次成功。
  FakeKernel kernel{ack(kSeq - 1, -ENODEV), ack(kSeq, 0)};
  const auto result = await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
                                        Clock::now() + std::chrono::seconds(1));
  EXPECT_TRUE(result.ok());
  EXPECT_EQ(kernel.receivers, 2);
}

TEST(NetlinkWireTest, OnlyForeignSeqTimesOut) {
  FakeKernel kernel{ack(kSeq + 1, 0)};
  const auto result =
      await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
                        Clock::now() + std::chrono::milliseconds(250));
  ASSERT_FALSE(result.ok());
  EXPECT_EQ(result.error().code, ErrorCode::kTimeout);
  // 不应在第一次读到不相关报文时就返回。
  EXPECT_GE(kernel.receivers, 2);
}

TEST(NetlinkWireTest, MapsKernelErrnoToErrorCode) {
  struct Case {
    int negated;
    ErrorCode expected;
  };
  const Case cases[] = {
      {-EPERM, ErrorCode::kPermissionDenied},
      {-ENODEV, ErrorCode::kDeviceNotFound},
      {-EEXIST, ErrorCode::kAlreadyOpen},
      {-EINVAL, ErrorCode::kInvalidArgument},
      {-ENOMEM, ErrorCode::kInternal},
  };
  for (const auto &item : cases) {
    FakeKernel kernel{ack(kSeq, item.negated)};
    const auto result =
        await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
                          Clock::now() + std::chrono::seconds(1));
    ASSERT_FALSE(result.ok()) << item.negated;
    EXPECT_EQ(result.error().code, item.expected) << item.negated;
  }
}

TEST(NetlinkWireTest, AcceptsDone) {
  std::vector<char> batch;
  append_message(batch, kSeq, NLMSG_DONE, 0, 0);
  FakeKernel kernel{batch};
  const auto result = await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
                                        Clock::now() + std::chrono::seconds(1));
  EXPECT_TRUE(result.ok());
}

TEST(NetlinkWireTest, ReadsMultipleBatchesUntilAck) {
  // 一次 recv 只收一半：先来一条无关多播（seq 0），再来 ACK。
  FakeKernel kernel{ack(0, 0), ack(kSeq, 0)};
  const auto result = await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
                                        Clock::now() + std::chrono::seconds(1));
  EXPECT_TRUE(result.ok());
  EXPECT_EQ(kernel.receivers, 2);
}

TEST(NetlinkWireTest, ReportsSocketClosed) {
  const auto closed = [](void *, std::size_t) -> ssize_t { return 0; };
  const auto now = []() { return Clock::now(); };
  const auto result = await_netlink_ack(kSeq, closed, now,
                                        Clock::now() + std::chrono::seconds(1));
  ASSERT_FALSE(result.ok());
  EXPECT_EQ(result.error().code, ErrorCode::kInternal);
}

TEST(NetlinkWireTest, RequestHeaderCarriesSeqAndRequestFlags) {
  nlmsghdr header{};
  fill_request_header(header, RTM_NEWLINK, 0, kSeq);
  EXPECT_EQ(header.nlmsg_type, RTM_NEWLINK);
  EXPECT_EQ(header.nlmsg_seq, kSeq);
  EXPECT_EQ(header.nlmsg_pid, 0U);
  EXPECT_NE(header.nlmsg_flags & NLM_F_REQUEST, 0);
  EXPECT_NE(header.nlmsg_flags & NLM_F_ACK, 0);
}

} // namespace
} // namespace diesel::platform::net::detail
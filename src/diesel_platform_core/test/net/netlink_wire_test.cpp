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
void append_message(std::vector<char>& buffer, std::uint32_t seq, std::uint16_t type, int error,
                    std::uint32_t pid) {
    const std::size_t offset = buffer.size();
    const std::size_t payload = type == NLMSG_ERROR ? NLMSG_LENGTH(sizeof(nlmsgerr)) : NLMSG_HDRLEN;
    // 两条报文必须按 NLMSG_ALIGN 紧排，否则第二条的头部落在填充字节上。
    buffer.resize(offset + NLMSG_ALIGN(payload), 0);
    auto* header = reinterpret_cast<nlmsghdr*>(buffer.data() + offset);
    header->nlmsg_len = static_cast<std::uint32_t>(payload);
    header->nlmsg_type = type;
    header->nlmsg_flags = 0;
    header->nlmsg_seq = seq;
    header->nlmsg_pid = pid;
    if (type == NLMSG_ERROR) {
        auto* body = reinterpret_cast<nlmsgerr*>(NLMSG_DATA(header));
        body->error = error;
        body->msg.nlmsg_seq = seq;
        body->msg.nlmsg_pid = pid;
    }
}

/// 追加一条带 `rtattr` 链的 RTM_NEWLINK 报文（固定 ifinfomsg 之后）。
std::vector<char> newlink_with_attrs(std::uint32_t seq, const std::vector<char>& attrs) {
    std::vector<char> body(NLMSG_HDRLEN + sizeof(ifinfomsg) + attrs.size(), 0);
    auto* header = reinterpret_cast<nlmsghdr*>(body.data());
    header->nlmsg_len = static_cast<std::uint32_t>(body.size());
    header->nlmsg_type = RTM_NEWLINK;
    header->nlmsg_seq = seq;
    if (!attrs.empty()) {
        std::memcpy(body.data() + NLMSG_HDRLEN + sizeof(ifinfomsg), attrs.data(), attrs.size());
    }
    return body;
}

/// 编码一个 `rtattr`；`len` 传 0 表示按实际长度填写。
std::vector<char> encode_attr(std::uint16_t type, const std::string& payload,
                              std::uint16_t len = 0) {
    std::vector<char> out(RTA_ALIGN(RTA_LENGTH(payload.size())), 0);
    auto* attr = reinterpret_cast<rtattr*>(out.data());
    attr->rta_len = len != 0 ? len : static_cast<std::uint16_t>(RTA_LENGTH(payload.size()));
    attr->rta_type = type;
    if (!payload.empty()) {
        std::memcpy(out.data() + RTA_LENGTH(0), payload.data(), payload.size());
    }
    return out;
}

/// 假 socket：每次 receive() 弹出一批编码片段，用完后报 EAGAIN。
class FakeKernel {
  public:
    FakeKernel(std::initializer_list<std::vector<char>> batches) : batches_(batches) {
    }

    ssize_t receive(void* buffer, std::size_t size) {
        receivers += 1;
        if (next_ >= batches_.size()) {
            errno = EAGAIN;
            return -1;
        }
        const auto& batch = batches_[next_++];
        if (batch.size() > size) {
            ADD_FAILURE() << "测试批次超过单次读取缓冲";
            return -1;
        }
        std::memcpy(buffer, batch.data(), batch.size());
        return static_cast<ssize_t>(batch.size());
    }

    std::function<ssize_t(void*, std::size_t)> receiver() {
        return [this](void* buffer, std::size_t size) { return receive(buffer, size); };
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
    const auto result = await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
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
        {-EPERM, ErrorCode::kPermissionDenied}, {-ENODEV, ErrorCode::kDeviceNotFound},
        {-EEXIST, ErrorCode::kAlreadyOpen},     {-EINVAL, ErrorCode::kInvalidArgument},
        {-ENOMEM, ErrorCode::kInternal},
    };
    for (const auto& item : cases) {
        FakeKernel kernel{ack(kSeq, item.negated)};
        const auto result = await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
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
    const auto closed = [](void*, std::size_t) -> ssize_t { return 0; };
    const auto now = []() { return Clock::now(); };
    const auto result =
        await_netlink_ack(kSeq, closed, now, Clock::now() + std::chrono::seconds(1));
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

Result<void> await_once(const std::vector<char>& batch) {
    FakeKernel kernel{batch};
    return await_netlink_ack(kSeq, kernel.receiver(), kernel.clock(),
                             Clock::now() + std::chrono::seconds(1));
}

// ---------------------------------------------------------------------------
// 畸形报文：长度越界 / 类型与长度不匹配 / 属性嵌套越界。
// 旧实现（dev:src/net/netlink_backend.cpp send_request）不做长度校验，
// 且收不到 ACK 也返回成功，畸形回包会被静默当成成功。
// ---------------------------------------------------------------------------

TEST(NetlinkWireTest, RejectsTruncatedHeaderLength) {
    // nlmsg_len < sizeof(nlmsghdr)：头部声称的长度连头都装不下。
    std::vector<char> batch(ack(kSeq, 0));
    auto* header = reinterpret_cast<nlmsghdr*>(batch.data());
    header->nlmsg_len = sizeof(nlmsghdr) - 4;
    const auto result = await_once(batch);
    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.error().code, ErrorCode::kInternal);
    EXPECT_NE(result.error().message.find("长度越界"), std::string::npos);
}

TEST(NetlinkWireTest, RejectsLengthBeyondRemainingBytes) {
    // 单条报文声明 4 KiB，本批实际只读到它自己的 36 字节。
    std::vector<char> batch(ack(kSeq, 0));
    auto* header = reinterpret_cast<nlmsghdr*>(batch.data());
    header->nlmsg_len = 4096;
    const auto result = await_once(batch);
    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.error().code, ErrorCode::kInternal);
    EXPECT_NE(result.error().message.find("长度越界"), std::string::npos);
}

TEST(NetlinkWireTest, RejectsAckShorterThanNlmsgerr) {
    // 类型自称 NLMSG_ERROR（应带 nlmsgerr），长度却只有头。
    std::vector<char> batch(NLMSG_HDRLEN, 0);
    auto* header = reinterpret_cast<nlmsghdr*>(batch.data());
    header->nlmsg_len = NLMSG_HDRLEN;
    header->nlmsg_type = NLMSG_ERROR;
    header->nlmsg_seq = kSeq;
    const auto result = await_once(batch);
    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.error().code, ErrorCode::kInternal);
}

TEST(NetlinkWireTest, RejectsAttrChainOverflow) {
    // 第二条属性的 rta_len 超出报文尾部（伪造嵌套深度的典型形态）。
    std::vector<char> attrs = encode_attr(IFLA_IFNAME, "cam0");
    attrs.resize(attrs.size() + sizeof(rtattr), 0);
    auto* second = reinterpret_cast<rtattr*>(attrs.data() + RTA_ALIGN(RTA_LENGTH(5)));
    second->rta_len = 512;
    second->rta_type = IFLA_MTU;
    const auto result = await_once(newlink_with_attrs(kSeq, attrs));
    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.error().code, ErrorCode::kInternal);
    EXPECT_NE(result.error().message.find("长度越界"), std::string::npos);
}

TEST(NetlinkWireTest, RejectsAttrHeaderStraddlingBoundary) {
    // 报文末尾只剩 2 字节，装不下完整的 rtattr 头。
    std::vector<char> attrs = encode_attr(IFLA_IFNAME, "cam0");
    attrs.resize(attrs.size() + 2, 0);
    const auto result = await_once(newlink_with_attrs(kSeq, attrs));
    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.error().code, ErrorCode::kInternal);
}

TEST(NetlinkWireTest, RejectsZeroLengthAttr) {
    // rta_len = 0 会让「按 rta_len 前进」的遍历原地打转。
    std::vector<char> attrs = encode_attr(IFLA_MTU, std::string(4, '\0'));
    reinterpret_cast<rtattr*>(attrs.data())->rta_len = 0;
    const auto result = await_once(newlink_with_attrs(kSeq, attrs));
    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.error().code, ErrorCode::kInternal);
}

TEST(NetlinkWireTest, AcceptsWellFormedAttrChain) {
    // 对照组：合法属性链必须通过，证明上面的拒绝并非「一律拒绝」。
    std::vector<char> attrs = encode_attr(IFLA_IFNAME, "cam0");
    const std::vector<char> mtu = encode_attr(IFLA_MTU, std::string(4, '\0'));
    attrs.insert(attrs.end(), mtu.begin(), mtu.end());
    const std::vector<char> master = encode_attr(IFLA_MASTER, std::string(4, '\0'));
    attrs.insert(attrs.end(), master.begin(), master.end());

    std::vector<char> batch = newlink_with_attrs(kSeq, attrs);
    const std::vector<char> tail = ack(kSeq, 0);
    batch.insert(batch.end(), tail.begin(), tail.end());

    const auto result = await_once(batch);
    EXPECT_TRUE(result.ok()) << result.error().message;
}

TEST(NetlinkWireTest, AcceptsSeveralMessagesInOneBatch) {
    // 一批里多条报文：无关多播 → 本请求的 RTM_NEWLINK → ACK。
    // NLMSG_NEXT 在同一表达式里改并读剩余长度，游标错位时读不到 ACK。
    std::vector<char> batch = ack(0, 0);
    const std::vector<char> link = newlink_with_attrs(kSeq, encode_attr(IFLA_IFNAME, "cam0"));
    batch.insert(batch.end(), link.begin(), link.end());
    const std::vector<char> tail = ack(kSeq, 0);
    batch.insert(batch.end(), tail.begin(), tail.end());

    const auto result = await_once(batch);
    EXPECT_TRUE(result.ok()) << result.error().message;
}

} // namespace
} // namespace diesel::platform::net::detail
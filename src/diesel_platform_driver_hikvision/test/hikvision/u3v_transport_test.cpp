// U3V 传输层单测：用脚本化 BulkChannel 验证 READ/WRITE 事务、重试、PENDING、
// ACK id 校验、反向端点拒绝、请求 id 回绕与 2048 B wedge 防护；不接 libusb。

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "hikvision/u3v/protocol.hpp"
#include "hikvision/u3v/transport.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

/// 脚本化 Bulk 通道：send 记录帧，receive 按脚本回放；脚本耗尽即超时。
class ScriptedChannel final : public BulkChannel {
  public:
    ScriptedChannel(std::uint8_t out_endpoint_number, std::uint8_t in_endpoint_number)
        : out_(out_endpoint_number), in_(in_endpoint_number) {
    }

    std::uint8_t out_endpoint() const noexcept override {
        return out_;
    }

    std::uint8_t in_endpoint() const noexcept override {
        return in_;
    }

    Result<void> send(const std::uint8_t* data, std::size_t size,
                      std::uint32_t timeout_ms) override {
        if (send_fails) {
            return make_error(ErrorCode::kDisconnected, "伪设备发送失败");
        }
        sent_frames.emplace_back(data, data + size);
        send_timeouts.push_back(timeout_ms);
        return Result<void>::success();
    }

    Result<std::size_t> receive(std::uint8_t* data, std::size_t capacity,
                                std::uint32_t timeout_ms) override {
        receive_timeouts.push_back(timeout_ms);
        if (responses.empty()) {
            return make_error(ErrorCode::kTimeout, "伪设备：脚本没有更多应答");
        }
        std::vector<std::uint8_t> frame = std::move(responses.front());
        responses.pop_front();
        if (frame.size() > capacity) {
            return make_error(ErrorCode::kInvalidArgument, "伪设备应答超过接收缓冲");
        }
        if (!frame.empty()) {
            std::memcpy(data, frame.data(), frame.size());
        }
        return frame.size();
    }

    void push(std::vector<std::uint8_t> frame) {
        responses.push_back(std::move(frame));
    }

    void push_read_ack(std::uint16_t id, const std::vector<std::uint8_t>& payload) {
        push(encode_ack(Command::kReadMemoryAck, 0x0000, id, payload.data(), payload.size()));
    }

    std::uint8_t out_;
    std::uint8_t in_;
    bool send_fails = false;
    std::deque<std::vector<std::uint8_t>> responses;
    std::vector<std::vector<std::uint8_t>> sent_frames;
    std::vector<std::uint32_t> send_timeouts;
    std::vector<std::uint32_t> receive_timeouts;
};

std::vector<std::uint8_t> make_payload(std::size_t size, std::uint8_t seed) {
    std::vector<std::uint8_t> payload(size, 0);
    for (std::size_t index = 0; index < size; ++index) {
        payload[index] = static_cast<std::uint8_t>(seed + index);
    }
    return payload;
}

/// 组好通道并把裸指针交给调用方，便于检查发送记录。
std::unique_ptr<ScriptedChannel> make_channel(std::uint8_t out, std::uint8_t in,
                                              ScriptedChannel** raw) {
    auto channel = std::unique_ptr<ScriptedChannel>(new ScriptedChannel(out, in));
    *raw = channel.get();
    return channel;
}

TEST(u3vTransport, AltSettingOnlySwitchedWhenDifferent) {
    // 真机 probe4/probe5：对本来就是 alt 0 的设备发 SET_INTERFACE(0) 会让 bulk 端点
    // halt。打开路径只在目标 alt ≠ 当前 alt 时才允许切换，这里把规则钉住。
    EXPECT_FALSE(alt_setting_change_required(0, 0));
    EXPECT_TRUE(alt_setting_change_required(1, 0));
    EXPECT_FALSE(alt_setting_change_required(1, 1));
}

TEST(u3vTransport, TimeoutDerivation) {
    // 300 ms 响应时间 → 300*3+100 = 1000 ms；下限 500 ms、上限 2000 ms。
    EXPECT_EQ(transaction_timeout_ms(300), 1000U);
    EXPECT_EQ(transaction_timeout_ms(0), 500U);
    EXPECT_EQ(transaction_timeout_ms(5000), 2000U);
}

TEST(u3vTransport, CreateRejectsBadEndpoints) {
    ScriptedChannel* raw = nullptr;
    auto reversed = LibusbRegisterIo::create(make_channel(0x81, 0x01, &raw));
    ASSERT_FALSE(reversed.ok());
    EXPECT_NE(reversed.error().message.find("反向端点"), std::string::npos);

    auto in_without_dir = LibusbRegisterIo::create(make_channel(0x01, 0x01, &raw));
    ASSERT_FALSE(in_without_dir.ok());
    EXPECT_NE(in_without_dir.error().message.find("IN 方向位"), std::string::npos);

    auto endpoint_zero = LibusbRegisterIo::create(make_channel(0x00, 0x81, &raw));
    ASSERT_FALSE(endpoint_zero.ok());
    EXPECT_NE(endpoint_zero.error().message.find("端点 0"), std::string::npos);

    auto null_channel = LibusbRegisterIo::create(nullptr);
    EXPECT_FALSE(null_channel.ok());
}

TEST(u3vTransport, ReadOnceGoldenRequest) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> payload = make_payload(4, 0x10);
    raw->push_read_ack(kFirstRequestId, payload);

    auto read = io.value()->read_once(0x1000, 4);
    ASSERT_TRUE(read.ok());
    EXPECT_EQ(read.value(), payload);
    ASSERT_EQ(raw->sent_frames.size(), 1U);

    auto header = decode_header(raw->sent_frames[0].data(), raw->sent_frames[0].size());
    ASSERT_TRUE(header.ok());
    EXPECT_EQ(header.value().command, static_cast<std::uint16_t>(Command::kReadMemoryCmd));
    EXPECT_EQ(header.value().id, kFirstRequestId);
    EXPECT_EQ(header.value().size, kReadCommandPayloadSize);
    EXPECT_EQ(load_u64_le(raw->sent_frames[0].data() + kHeaderSize), 0x1000U);
    EXPECT_EQ(load_u16_le(raw->sent_frames[0].data() + kHeaderSize + 10), 4U);

    // 单次事务超时由 ABRM 响应时间推导（300 ms → 1000 ms）。
    EXPECT_EQ(raw->send_timeouts[0], 1000U);
    EXPECT_EQ(raw->receive_timeouts[0], 1000U);
}

TEST(u3vTransport, AckIdMismatchIsDiscarded) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> payload = make_payload(4, 0x20);
    // 先回一条 id 不同的迟到 ACK，再回正确 ACK：必须丢弃前者、只重收不重发。
    raw->push_read_ack(static_cast<std::uint16_t>(kFirstRequestId + 1), payload);
    raw->push_read_ack(kFirstRequestId, payload);

    auto read = io.value()->read_once(0x1000, 4);
    ASSERT_TRUE(read.ok());
    EXPECT_EQ(read.value(), payload);
    EXPECT_EQ(raw->sent_frames.size(), 1U);
    EXPECT_EQ(io.value()->stats().discarded_acks, 1U);
}

TEST(u3vTransport, PendingAckIsWaitedOut) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> payload = make_payload(8, 0x30);
    raw->push(encode_pending_ack(500, kFirstRequestId));
    raw->push_read_ack(kFirstRequestId, payload);

    auto read = io.value()->read_once(0x44, 8);
    ASSERT_TRUE(read.ok());
    EXPECT_EQ(read.value(), payload);
    EXPECT_EQ(io.value()->stats().pending_acks, 1U);
    EXPECT_EQ(io.value()->stats().commands_sent, 1U);
}

TEST(u3vTransport, WrongAckCommandIsDiscarded) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> payload = make_payload(4, 0x40);
    raw->push(encode_ack(Command::kWriteMemoryAck, 0x0000, kFirstRequestId));
    raw->push_read_ack(kFirstRequestId, payload);

    auto read = io.value()->read_once(0x1000, 4);
    ASSERT_TRUE(read.ok());
    EXPECT_EQ(io.value()->stats().discarded_acks, 1U);
}

TEST(u3vTransport, StatusErrorMapsToPlatformCode) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    // 0x8003 = 地址无效：设备对未实现字段的典型回答。
    raw->push(encode_ack(Command::kReadMemoryAck, 0x8003, kFirstRequestId));
    auto read = io.value()->read_once(0x84, 64);
    ASSERT_FALSE(read.ok());
    EXPECT_EQ(read.error().code, ErrorCode::kNotSupported);
    EXPECT_EQ(read.error().vendor_code, 0x8003);
    EXPECT_NE(read.error().message.find("0x8003"), std::string::npos);
    EXPECT_EQ(raw->sent_frames.size(), 1U);
}

TEST(u3vTransport, TimeoutRetriesThenWedge) {
    ScriptedChannel* raw = nullptr;
    TransportOptions options;
    options.max_attempts = 3;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw), options);
    ASSERT_TRUE(io.ok());

    // 无脚本应答 → 每次 receive 超时；连续 3 次触发 wedge 判定。
    auto read = io.value()->read_once(0x0, 4);
    ASSERT_FALSE(read.ok());
    EXPECT_EQ(read.error().code, ErrorCode::kTimeout);
    EXPECT_EQ(raw->sent_frames.size(), 3U);
    EXPECT_EQ(io.value()->stats().commands_sent, 3U);
    EXPECT_EQ(io.value()->stats().retries, 2U);
    EXPECT_EQ(io.value()->stats().wedges, 1U);
    EXPECT_NE(read.error().message.find("必须物理拔插"), std::string::npos);
    EXPECT_NE(read.error().message.find("连续超时 3 次"), std::string::npos);
}

TEST(u3vTransport, SendFailureIsNotRetried) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());
    raw->send_fails = true;

    auto read = io.value()->read_once(0x0, 4);
    ASSERT_FALSE(read.ok());
    EXPECT_EQ(read.error().code, ErrorCode::kDisconnected);
    EXPECT_EQ(io.value()->stats().commands_sent, 1U);
}

TEST(u3vTransport, ReverseEndpointTrafficRejected) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    // 在 IN 端点上收到请求帧 = 端点接反；立刻报错而不是继续等。
    auto request = encode_read_command(0x0, 4, kFirstRequestId);
    ASSERT_TRUE(request.ok());
    raw->push(request.value());

    auto read = io.value()->read_once(0x0, 4);
    ASSERT_FALSE(read.ok());
    EXPECT_EQ(read.error().code, ErrorCode::kInternal);
    EXPECT_NE(read.error().message.find("端点方向错误"), std::string::npos);
}

TEST(u3vTransport, SingleReadLimitRejects2048) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    auto read = io.value()->read_once(0x0, 2048);
    ASSERT_FALSE(read.ok());
    EXPECT_EQ(read.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(read.error().message.find("2048"), std::string::npos);
    EXPECT_NE(read.error().message.find("1500"), std::string::npos);
    // 拒绝发生在发帧之前：事务数必须为 0。
    EXPECT_TRUE(raw->sent_frames.empty());

    EXPECT_EQ(kSingleReadLimit, 1500U);
    EXPECT_GT(kReceiveBufferSize, kSingleReadLimit);
}

TEST(u3vTransport, LargeReadIsSplitIntoTransactions) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    raw->push_read_ack(kFirstRequestId, make_payload(1500, 0x01));
    raw->push_read_ack(static_cast<std::uint16_t>(kFirstRequestId + 1), make_payload(1500, 0x02));
    raw->push_read_ack(static_cast<std::uint16_t>(kFirstRequestId + 2), make_payload(1000, 0x03));

    auto read = io.value()->read(0x100000, 4000);
    ASSERT_TRUE(read.ok());
    EXPECT_EQ(read.value().size(), 4000U);
    ASSERT_EQ(raw->sent_frames.size(), 3U);

    const std::vector<std::uint32_t> chunks = plan_chunks(4000, kSingleReadLimit);
    std::uint64_t offset = 0;
    for (std::size_t index = 0; index < raw->sent_frames.size(); ++index) {
        const std::vector<std::uint8_t>& frame = raw->sent_frames[index];
        EXPECT_EQ(load_u64_le(frame.data() + kHeaderSize), 0x100000U + offset);
        EXPECT_EQ(load_u16_le(frame.data() + kHeaderSize + 10), chunks[index]);
        offset += chunks[index];
    }
    EXPECT_EQ(io.value()->stats().commands_sent, 3U);
}

TEST(u3vTransport, RequestIdWraps) {
    ScriptedChannel* raw = nullptr;
    TransportOptions options;
    options.first_request_id = 0xfffe;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw), options);
    ASSERT_TRUE(io.ok());

    // 0xfffe → 0xffff 保留 → 1 → 2。
    raw->push_read_ack(0xfffe, make_payload(1, 0x01));
    raw->push_read_ack(0x0001, make_payload(1, 0x02));
    raw->push_read_ack(0x0002, make_payload(1, 0x03));

    EXPECT_EQ(io.value()->current_request_id(), 0xfffe);
    EXPECT_TRUE(io.value()->read_once(0x0, 1).ok());
    EXPECT_TRUE(io.value()->read_once(0x0, 1).ok());
    EXPECT_TRUE(io.value()->read_once(0x0, 1).ok());
    ASSERT_EQ(raw->sent_frames.size(), 3U);

    auto first = decode_header(raw->sent_frames[0].data(), raw->sent_frames[0].size());
    auto second = decode_header(raw->sent_frames[1].data(), raw->sent_frames[1].size());
    auto third = decode_header(raw->sent_frames[2].data(), raw->sent_frames[2].size());
    ASSERT_TRUE(first.ok());
    ASSERT_TRUE(second.ok());
    ASSERT_TRUE(third.ok());
    EXPECT_EQ(first.value().id, 0xfffe);
    EXPECT_EQ(second.value().id, 0x0001);
    EXPECT_EQ(third.value().id, 0x0002);
}

TEST(u3vTransport, WritePathChecksAckCount) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> data = make_payload(2, 0xaa);
    const std::vector<std::uint8_t> write_ack_payload = {0, 0, 2, 0}; // 2 B 保留 + 已写入字节数
    raw->push(encode_ack(Command::kWriteMemoryAck, 0x0000, kFirstRequestId,
                         write_ack_payload.data(), write_ack_payload.size()));

    auto write = io.value()->write_once(0x1d0, data.data(), data.size());
    ASSERT_TRUE(write.ok());
    ASSERT_EQ(raw->sent_frames.size(), 1U);

    auto header = decode_header(raw->sent_frames[0].data(), raw->sent_frames[0].size());
    ASSERT_TRUE(header.ok());
    EXPECT_EQ(header.value().command, static_cast<std::uint16_t>(Command::kWriteMemoryCmd));
    EXPECT_EQ(header.value().size, 10U);
    EXPECT_EQ(load_u64_le(raw->sent_frames[0].data() + kHeaderSize), 0x1d0U);
    const std::vector<std::uint8_t> written(raw->sent_frames[0].begin() + kHeaderSize + 8,
                                            raw->sent_frames[0].end());
    EXPECT_EQ(written, data);

    // 设备报告写入字节数与请求不符 → 必须报错。
    const std::vector<std::uint8_t> bad_count = {0, 0, 5, 0};
    raw->push(encode_ack(Command::kWriteMemoryAck, 0x0000,
                         static_cast<std::uint16_t>(kFirstRequestId + 1), bad_count.data(),
                         bad_count.size()));
    auto bad_write = io.value()->write_once(0x1d0, data.data(), data.size());
    ASSERT_FALSE(bad_write.ok());
    EXPECT_NE(bad_write.error().message.find("写入 5 B"), std::string::npos);
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v

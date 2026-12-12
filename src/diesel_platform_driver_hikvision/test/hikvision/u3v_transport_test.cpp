// U3V 传输层单测：用脚本化 BulkChannel 验证 READ/WRITE 事务、重试、PENDING、
// ACK id 校验、反向端点拒绝、请求 id 回绕，以及「按帧头长度精确收满」的收帧语义
// （旧实现用单次 bulk_transfer + 2048 B 缓冲，2048 B READ 的 2060 B ACK 会溢出
// 缓冲并失步，被误诊为设备 wedge）；不接 libusb。

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "hikvision/u3v/protocol.hpp"
#include "hikvision/u3v/transport.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

/// 组一帧 ACK 并断言成功（`encode_ack` 现在用 `Result` 报告非法长度）。
std::vector<std::uint8_t> ack_frame(Command command, std::uint16_t status, std::uint16_t id,
                                    const std::uint8_t* payload = nullptr,
                                    std::size_t payload_size = 0) {
    auto frame = encode_ack(command, status, id, payload, payload_size);
    if (!frame.ok()) {
        ADD_FAILURE() << "组 ACK 失败: " << frame.error().message;
        return {};
    }
    return frame.value();
}

/// 脚本化 Bulk 通道：send 记录帧；receive 按「一次 bulk 传输的字节块」回放，
/// 每次最多交付当前块剩余字节与 capacity 的较小者，脚本耗尽即超时。
/// 这既能模拟真机「一帧一次传完」，也能模拟一帧跨多次传输到达。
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
        // 模拟「设备在收到第 n 次重发之后才恢复」：把挂在该次发送后的应答入队。
        for (auto it = after_send.begin(); it != after_send.end();) {
            if (it->first == sent_frames.size()) {
                chunks.push_back(std::move(it->second));
                it = after_send.erase(it);
            } else {
                ++it;
            }
        }
        return Result<void>::success();
    }

    Result<std::size_t> receive(std::uint8_t* data, std::size_t capacity,
                                std::uint32_t timeout_ms) override {
        receive_timeouts.push_back(timeout_ms);
        receive_capacities.push_back(capacity);
        if (chunks.empty()) {
            return make_error(ErrorCode::kTimeout, "伪设备：脚本没有更多应答");
        }
        // 真机 bulk IN 在主机缓冲填满处结束传输，剩余字节留在端点里；
        // 这里如实模拟：只交付 capacity 字节，剩下的继续留在当前块。
        std::vector<std::uint8_t>& chunk = chunks.front();
        const std::size_t taken = std::min(capacity, chunk.size());
        if (taken > 0) {
            std::memcpy(data, chunk.data(), taken);
        }
        chunk.erase(chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(taken));
        if (chunk.empty()) {
            chunks.pop_front();
        }
        return taken;
    }

    /// 推入「一次 bulk 传输」的字节块（可以只是半帧）。
    void push(std::vector<std::uint8_t> bytes) {
        chunks.push_back(std::move(bytes));
    }

    /// 第 `send_number` 次 send 成功后才入队的应答（1 起计）。
    void push_after_send(std::size_t send_number, std::vector<std::uint8_t> bytes) {
        after_send.emplace_back(send_number, std::move(bytes));
    }

    void push_read_ack(std::uint16_t id, const std::vector<std::uint8_t>& payload) {
        push(ack_frame(Command::kReadMemoryAck, 0x0000, id, payload.data(), payload.size()));
    }

    std::uint8_t out_;
    std::uint8_t in_;
    bool send_fails = false;
    std::deque<std::vector<std::uint8_t>> chunks;
    std::vector<std::vector<std::uint8_t>> sent_frames;
    std::vector<std::uint32_t> send_timeouts;
    std::vector<std::uint32_t> receive_timeouts;
    /// 每次 receive 申请的字节数，用于断言「按头声明的剩余长度精确收取」。
    std::vector<std::size_t> receive_capacities;
    std::vector<std::pair<std::size_t, std::vector<std::uint8_t>>> after_send;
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
    raw->push(ack_frame(Command::kWriteMemoryAck, 0x0000, kFirstRequestId));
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
    raw->push(ack_frame(Command::kReadMemoryAck, 0x8003, kFirstRequestId));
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
    // 排障建议保留，但不再断言「必须物理拔插」这种旧误诊结论。
    EXPECT_NE(read.error().message.find("断电重连"), std::string::npos);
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

// 旧实现：单次 bulk_transfer 把「收到的字节」当整帧，接收缓冲仅 2048 B。2048 B READ
// 的 ACK 是 12+2048=2060 B → 主机只收 2048 B、12 B 滞留端点 → 失步 → 全超时，被
// 误诊为「设备固件 wedge」。下面用例把正确的收帧语义钉住。
TEST(u3vTransport, FullFrameAckLargerThanLegacyBufferIsReceived) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> payload = make_payload(2048, 0x50);
    // 2060 B 一次到达（真机行为），远超旧缓冲的 2048 B。
    raw->push(ack_frame(Command::kReadMemoryAck, 0x0000, kFirstRequestId, payload.data(),
                        payload.size()));

    auto read = io.value()->read_once(0x1000, 2048);
    ASSERT_TRUE(read.ok()) << read.error().message;
    EXPECT_EQ(read.value(), payload);
    EXPECT_EQ(io.value()->stats().discarded_acks, 0U);
    // 关键不变量：第一次收帧就把整个接收缓冲交出去（libusb 的 bulk IN 按主机申请
    // 长度分帧，申请得比设备要发的短就会 OVERFLOW/IO）。真机一帧一次到达时只需一次
    // 传输，因此这里只断言「申请长度 = 接收缓冲」。
    ASSERT_EQ(raw->receive_capacities.size(), 1U);
    EXPECT_EQ(raw->receive_capacities[0], kReceiveBufferSize);
    EXPECT_GE(raw->receive_capacities[0], 12U + 2048U);

    // 1500 B 只是分片策略上限；真实不变量 12+1500<=65547 由 transport.hpp 的
    // static_assert 在编译期保证，不再用运行时断言代替。
    EXPECT_EQ(kSingleReadLimit, 1500U);
}

TEST(u3vTransport, AckSplitAcrossTwoBulkTransfersIsReassembled) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> payload = make_payload(2048, 0x60);
    const std::vector<std::uint8_t> frame =
        ack_frame(Command::kReadMemoryAck, 0x0000, kFirstRequestId, payload.data(), payload.size());
    ASSERT_EQ(frame.size(), 12U + 2048U);
    // 一帧跨两次 bulk 传输：先 12 B 头，再 2048 B payload。
    raw->push(std::vector<std::uint8_t>(frame.begin(), frame.begin() + 12));
    raw->push(std::vector<std::uint8_t>(frame.begin() + 12, frame.end()));

    auto read = io.value()->read_once(0x1000, 2048);
    ASSERT_TRUE(read.ok()) << read.error().message;
    EXPECT_EQ(read.value(), payload);
    EXPECT_EQ(io.value()->stats().discarded_acks, 0U);
    // 第一次申请整缓冲（设备短包在帧尾结束传输），第二次只补帧内剩余字节。
    ASSERT_EQ(raw->receive_capacities.size(), 2U);
    EXPECT_EQ(raw->receive_capacities[0], kReceiveBufferSize);
    EXPECT_EQ(raw->receive_capacities[1], 2048U);
}

TEST(u3vTransport, TruncatedOversizeFrameIsDiscardedAndRetried) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> payload = make_payload(8, 0x70);
    std::vector<std::uint8_t> truncated =
        ack_frame(Command::kReadMemoryAck, 0x0000, kFirstRequestId, payload.data(), payload.size());
    // 把帧头 size 改成 0xffff：声明 65535 B，实际后面只有 8 B → 收不满。
    truncated[8] = 0xff;
    truncated[9] = 0xff;
    raw->push(truncated);
    // 坏帧会把后续字节当 payload 吞掉，因此恢复应答挂在第 2 次 send（重发）之后。
    raw->push_after_send(2, ack_frame(Command::kReadMemoryAck, 0x0000, kFirstRequestId,
                                      payload.data(), payload.size()));

    auto read = io.value()->read_once(0x1000, 8);
    ASSERT_TRUE(read.ok()) << read.error().message;
    EXPECT_EQ(read.value(), payload);
    // 坏帧被丢弃并计一次 discarded_acks，随后重发同一请求 id 并成功。
    EXPECT_EQ(io.value()->stats().discarded_acks, 1U);
    EXPECT_EQ(io.value()->stats().retries, 1U);
    EXPECT_EQ(io.value()->stats().commands_sent, 2U);
}

TEST(u3vTransport, PendingAckWithoutMatchingIdIsRejected) {
    ScriptedChannel* raw = nullptr;
    auto io = LibusbRegisterIo::create(make_channel(0x01, 0x81, &raw));
    ASSERT_TRUE(io.ok());

    const std::vector<std::uint8_t> payload = make_payload(4, 0x80);
    // PENDING 必须回显本次请求 id；id 对不上说明是上一条命令的残留，不能当「还在处理」。
    raw->push(encode_pending_ack(500, static_cast<std::uint16_t>(kFirstRequestId + 1)));
    raw->push(ack_frame(Command::kReadMemoryAck, 0x0000, kFirstRequestId, payload.data(),
                        payload.size()));

    auto read = io.value()->read_once(0x44, 4);
    ASSERT_TRUE(read.ok()) << read.error().message;
    EXPECT_EQ(read.value(), payload);
    EXPECT_EQ(io.value()->stats().discarded_acks, 1U);
    EXPECT_EQ(io.value()->stats().pending_acks, 0U);
    EXPECT_EQ(io.value()->stats().commands_sent, 1U);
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
    raw->push(ack_frame(Command::kWriteMemoryAck, 0x0000, kFirstRequestId, write_ack_payload.data(),
                        write_ack_payload.size()));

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
    raw->push(ack_frame(Command::kWriteMemoryAck, 0x0000,
                        static_cast<std::uint16_t>(kFirstRequestId + 1), bad_count.data(),
                        bad_count.size()));
    auto bad_write = io.value()->write_once(0x1d0, data.data(), data.size());
    ASSERT_FALSE(bad_write.ok());
    EXPECT_NE(bad_write.error().message.find("写入 5 B"), std::string::npos);
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v

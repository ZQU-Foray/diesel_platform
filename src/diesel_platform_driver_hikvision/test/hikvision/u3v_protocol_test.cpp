// U3VCP 协议层单测：组帧 golden bytes、解帧校验、状态分类与 wedge 判定。

#include <gtest/gtest.h>

#include <cstdint>
#include <initializer_list>
#include <string>
#include <vector>

#include "hikvision/u3v/protocol.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

std::vector<std::uint8_t> bytes_of(std::initializer_list<unsigned> values) {
    std::vector<std::uint8_t> bytes;
    bytes.reserve(values.size());
    for (unsigned value : values) {
        bytes.push_back(static_cast<std::uint8_t>(value));
    }
    return bytes;
}

TEST(u3vProtocol, ReadCommandGoldenBytes) {
    auto encoded = encode_read_command(0x0102030405060708ULL, 0x1234, 0x2000);
    ASSERT_TRUE(encoded.ok());

    // 头：magic 'U3VC'、field=ACK_REQUEST(0x4000)、command=0x0800、size=12、id=0x2000；
    // payload：地址小端 8 B + 保留 2 B + 长度小端 2 B。
    const std::vector<std::uint8_t> expected = bytes_of({
        0x55, 0x33, 0x56, 0x43, 0x00, 0x40, 0x00, 0x08, 0x0c, 0x00, 0x00, 0x20,
        0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x00, 0x00, 0x34, 0x12,
    });
    EXPECT_EQ(encoded.value(), expected);

    auto header = decode_header(encoded.value().data(), encoded.value().size());
    ASSERT_TRUE(header.ok());
    EXPECT_EQ(header.value().magic, kMagic);
    EXPECT_EQ(header.value().field, kFlagRequestAck);
    EXPECT_EQ(header.value().command, static_cast<std::uint16_t>(Command::kReadMemoryCmd));
    EXPECT_EQ(header.value().size, kReadCommandPayloadSize);
    EXPECT_EQ(header.value().id, 0x2000);
}

TEST(u3vProtocol, WriteCommandGoldenBytes) {
    const std::vector<std::uint8_t> data = bytes_of({0xde, 0xad, 0xbe, 0xef});
    auto encoded = encode_write_command(0x1d0, data.data(), data.size(), 0x2001);
    ASSERT_TRUE(encoded.ok());

    // size = 8 B 地址 + 4 B 数据 = 12 (0x0c)；payload 紧跟地址。
    const std::vector<std::uint8_t> expected = bytes_of({
        0x55, 0x33, 0x56, 0x43, 0x00, 0x40, 0x02, 0x08, 0x0c, 0x00, 0x01, 0x20,
        0xd0, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xde, 0xad, 0xbe, 0xef,
    });
    EXPECT_EQ(encoded.value(), expected);
}

TEST(u3vProtocol, DecodeFrameRoundtripAndLengthChecks) {
    auto empty_write = encode_write_command(0x0, nullptr, 0, 0x2002);
    ASSERT_FALSE(empty_write.ok());
    EXPECT_EQ(empty_write.error().code, ErrorCode::kInvalidArgument);

    const std::vector<std::uint8_t> data = bytes_of({1, 2, 3});
    auto frame = encode_write_command(0x44, data.data(), data.size(), 0x2003);
    ASSERT_TRUE(frame.ok());

    auto decoded = decode_frame(frame.value().data(), frame.value().size());
    ASSERT_TRUE(decoded.ok());
    EXPECT_EQ(decoded.value().header.size, 11);
    // WRITE_CMD 的 payload = 8 B 地址 + 数据，地址按小端展开。
    const std::vector<std::uint8_t> expected_payload = bytes_of({
        0x44,
        0x00,
        0x00,
        0x00,
        0x00,
        0x00,
        0x00,
        0x00,
        0x01,
        0x02,
        0x03,
    });
    EXPECT_EQ(decoded.value().payload, expected_payload);

    // 长度字段与实收字节不一致必须拒绝。
    auto truncated = decode_frame(frame.value().data(), frame.value().size() - 1);
    ASSERT_FALSE(truncated.ok());
    EXPECT_EQ(truncated.error().code, ErrorCode::kInternal);

    // 不足一个帧头。
    auto short_frame = decode_header(frame.value().data(), kHeaderSize - 1);
    EXPECT_FALSE(short_frame.ok());
}

TEST(u3vProtocol, DecodeRejectsBadMagicAndEventChannel) {
    std::vector<std::uint8_t> wrong_magic = bytes_of({
        0x00,
        0x00,
        0x00,
        0x00,
        0x00,
        0x40,
        0x00,
        0x08,
        0x00,
        0x00,
        0x00,
        0x20,
    });
    auto rejected = decode_frame(wrong_magic.data(), wrong_magic.size());
    ASSERT_FALSE(rejected.ok());
    EXPECT_EQ(rejected.error().code, ErrorCode::kInternal);
    EXPECT_NE(rejected.error().message.find("魔数"), std::string::npos);

    std::vector<std::uint8_t> event_frame = wrong_magic;
    event_frame[0] = 0x55;
    event_frame[1] = 0x33;
    event_frame[2] = 0x56;
    event_frame[3] = 0x45;
    auto event_rejected = decode_frame(event_frame.data(), event_frame.size());
    ASSERT_FALSE(event_rejected.ok());
    EXPECT_EQ(event_rejected.error().code, ErrorCode::kInternal);
    EXPECT_NE(event_rejected.error().message.find("事件通道"), std::string::npos);
}

TEST(u3vProtocol, AckStatusLivesAtOffset4AndValidation) {
    const std::vector<std::uint8_t> payload = bytes_of({0x11, 0x22, 0x33, 0x44});
    auto ack_result =
        encode_ack(Command::kReadMemoryAck, 0x0000, 0x2000, payload.data(), payload.size());
    ASSERT_TRUE(ack_result.ok()) << ack_result.error().message;
    const std::vector<std::uint8_t>& ack = ack_result.value();

    // ACK 的 status 在 offset 4（不是 offset 6）；offset 6 是应答命令码。
    EXPECT_EQ(ack[4], 0x00);
    EXPECT_EQ(ack[5], 0x00);
    EXPECT_EQ(ack[6], 0x01);
    EXPECT_EQ(ack[7], 0x08);

    auto decoded = decode_frame(ack.data(), ack.size());
    ASSERT_TRUE(decoded.ok());
    EXPECT_TRUE(validate_ack(decoded.value(), 0x2000, Command::kReadMemoryAck).ok());

    // id 不匹配：必须报错并带 id 线索。
    auto wrong_id = validate_ack(decoded.value(), 0x2001, Command::kReadMemoryAck);
    ASSERT_FALSE(wrong_id.ok());
    EXPECT_NE(wrong_id.error().message.find("id"), std::string::npos);

    // 命令码不匹配。
    auto wrong_command = validate_ack(decoded.value(), 0x2000, Command::kWriteMemoryAck);
    ASSERT_FALSE(wrong_command.ok());
    EXPECT_NE(wrong_command.error().message.find("命令码"), std::string::npos);

    // 状态码在 offset 4：0x8003 必须映射为「不支持寄存器地址」。
    auto failed_ack_result = encode_ack(Command::kReadMemoryAck, 0x8003, 0x2000);
    ASSERT_TRUE(failed_ack_result.ok()) << failed_ack_result.error().message;
    const std::vector<std::uint8_t>& failed_ack = failed_ack_result.value();
    auto failed_decoded = decode_frame(failed_ack.data(), failed_ack.size());
    ASSERT_TRUE(failed_decoded.ok());
    auto failed = validate_ack(failed_decoded.value(), 0x2000, Command::kReadMemoryAck);
    ASSERT_FALSE(failed.ok());
    EXPECT_EQ(failed.error().code, ErrorCode::kNotSupported);
    EXPECT_EQ(failed.error().vendor_code, 0x8003);
    EXPECT_NE(failed.error().message.find("0x8003"), std::string::npos);
    EXPECT_NE(failed.error().message.find("地址无效或该寄存器未实现"), std::string::npos);
}

TEST(u3vProtocol, PendingAckLayout) {
    auto pending = encode_pending_ack(500, 0x2002);
    auto decoded = decode_frame(pending.data(), pending.size());
    ASSERT_TRUE(decoded.ok());
    EXPECT_EQ(decoded.value().header.command, static_cast<std::uint16_t>(Command::kPendingAck));
    EXPECT_EQ(decoded.value().header.size, 4);
    EXPECT_EQ(load_u16_le(decoded.value().payload.data() + 2), 500);
}

TEST(u3vProtocol, StatusClassification) {
    EXPECT_EQ(status_message(0x0000), "成功");
    EXPECT_NE(status_message(0x8003).find("地址无效"), std::string::npos);
    EXPECT_NE(status_message(0x8004).find("写保护"), std::string::npos);
    EXPECT_NE(status_message(0x8006).find("权限"), std::string::npos);
    EXPECT_NE(status_message(0x9999).find("0x9999"), std::string::npos);

    EXPECT_EQ(categorize_status(0x0000), StatusCategory::kSuccess);
    EXPECT_EQ(categorize_status(0x8001), StatusCategory::kUnsupported);
    EXPECT_EQ(categorize_status(0x8003), StatusCategory::kUnsupported);
    EXPECT_EQ(categorize_status(0xa001), StatusCategory::kUnsupported);
    EXPECT_EQ(categorize_status(0x8004), StatusCategory::kPermission);
    EXPECT_EQ(categorize_status(0x8006), StatusCategory::kPermission);
    EXPECT_EQ(categorize_status(0x8002), StatusCategory::kGeneralError);

    EXPECT_EQ(error_code_for_status(0x0000), ErrorCode::kOk);
    EXPECT_EQ(error_code_for_status(0x8003), ErrorCode::kNotSupported);
    EXPECT_EQ(error_code_for_status(0x8004), ErrorCode::kPermissionDenied);
    EXPECT_EQ(error_code_for_status(0x8002), ErrorCode::kInvalidArgument);
    EXPECT_EQ(error_code_for_status(0x8007), ErrorCode::kBusy);
    EXPECT_EQ(error_code_for_status(0x800b), ErrorCode::kTimeout);
    EXPECT_EQ(error_code_for_status(0x8fff), ErrorCode::kSdkError);
}

TEST(u3vProtocol, RequestIdWrap) {
    EXPECT_EQ(next_request_id(0x2000), 0x2001);
    EXPECT_EQ(next_request_id(0x2001), 0x2002);
    EXPECT_EQ(next_request_id(0xfffd), 0xfffe);
    // 0xfffe 的下一条是 0xffff，但 0xffff 保留，回绕到 1。
    EXPECT_EQ(next_request_id(0xfffe), 1);
    EXPECT_EQ(next_request_id(0xffff), 1);
    EXPECT_EQ(next_request_id(0), 1);
}

TEST(u3vProtocol, PlanChunks) {
    // 本仓单次事务上限 1500 B，见 transport.hpp 的 kSingleReadLimit（实测 2048 会 wedge）。
    const std::vector<std::uint32_t> chunks = plan_chunks(4000, 1500);
    ASSERT_EQ(chunks.size(), 3U);
    EXPECT_EQ(chunks[0], 1500U);
    EXPECT_EQ(chunks[1], 1500U);
    EXPECT_EQ(chunks[2], 1000U);

    EXPECT_TRUE(plan_chunks(0, 1500).empty());
    const std::vector<std::uint32_t> exact = plan_chunks(1500, 1500);
    ASSERT_EQ(exact.size(), 1U);
    EXPECT_EQ(exact[0], 1500U);

    // 非末片按 4 B 对齐，最后一片保留余数。
    const std::vector<std::uint32_t> aligned = plan_chunks(3000, 1502);
    ASSERT_EQ(aligned.size(), 2U);
    EXPECT_EQ(aligned[0], 1500U);
    EXPECT_EQ(aligned[1], 1500U);
}

TEST(u3vProtocol, WedgeDetector) {
    WedgeDetector detector(3);
    EXPECT_FALSE(detector.wedged());
    EXPECT_TRUE(detector.hint().empty());

    detector.record_timeout();
    detector.record_timeout();
    EXPECT_EQ(detector.consecutive_timeouts(), 2U);
    EXPECT_FALSE(detector.wedged());

    // 一次成功会清零连续计数。
    detector.record_success();
    EXPECT_EQ(detector.consecutive_timeouts(), 0U);

    detector.record_timeout();
    detector.record_timeout();
    detector.record_timeout();
    EXPECT_TRUE(detector.wedged());
    EXPECT_NE(detector.hint().find("拔插"), std::string::npos);
    EXPECT_NE(detector.hint().find("U3VCP"), std::string::npos);
}

TEST(u3vProtocol, HexDump) {
    const std::vector<std::uint8_t> data = bytes_of({0x55, 0x33, 0x56, 0x43});
    EXPECT_EQ(hex_dump(data.data(), data.size()), "55 33 56 43");
    EXPECT_TRUE(hex_dump(nullptr, 0).empty());
    const std::vector<std::uint8_t> long_data(8, 0xaa);
    EXPECT_NE(hex_dump(long_data.data(), long_data.size(), 4).find("..."), std::string::npos);
}

TEST(u3vProtocol, CommandAndAckHelpers) {
    EXPECT_TRUE(is_command_code(0x0800));
    EXPECT_TRUE(is_command_code(0x0802));
    EXPECT_FALSE(is_command_code(0x0801));
    EXPECT_TRUE(is_acknowledge_code(0x0801));
    EXPECT_TRUE(is_acknowledge_code(0x0803));
    EXPECT_TRUE(is_acknowledge_code(0x0805));
    EXPECT_FALSE(is_acknowledge_code(0x0800));
    EXPECT_EQ(std::string(command_name(Command::kReadMemoryCmd)), "READ_MEMORY_CMD");
    EXPECT_EQ(std::string(status_name(Status::kInvalidAddress)), "INVALID_ADDRESS");
}

} // namespace
} // namespace diesel::platform::driver::hikvision::u3v

#include <array>
#include <cstring>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "diesel/platform/link/robolink_codec.hpp"
#include "diesel/platform/link/robolink_crc.hpp"

// B5-1 / B5-2 / B5-6 的「应拒的样本必须被拒、应受的样本必须被受」表驱动矩阵。
// 每条用例一个 variant，期望值写在表里；两侧都必须覆盖，只测一侧不构成证明。

namespace {

namespace link = diesel::platform::link;

// §4：槽位消息类的合法标志（与 robolink_codec.cpp class_flags_match 同源）。
constexpr std::uint8_t kFlagsEvent = 0x04;
constexpr std::uint8_t kFlagsEventResponse = 0x0C;
constexpr std::uint8_t kFlagsState = 0x00;
constexpr std::uint8_t kFlagsStateResponse = 0x08;
constexpr std::uint8_t kFlagsLatest = 0x02;

// §4：各消息载荷最小长度（HEADER 14 + SLOT_HEADER 6 之后）。
constexpr std::size_t kHelloMin = 26;
constexpr std::size_t kHelloAckMin = 8;
constexpr std::size_t kAckMin = 7;
constexpr std::size_t kStatusMin = 28;
constexpr std::size_t kStatusFull = 52;
constexpr std::size_t kControlMin = 48;
constexpr std::size_t kGimbalMin = 36;

void write_f32_le(std::vector<std::uint8_t>& bytes, std::size_t offset, float value)
{
    std::uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    for (unsigned index = 0; index < 4; ++index) {
        bytes[offset + index] = static_cast<std::uint8_t>(bits >> (8 * index));
    }
}

void write_u16_le(std::vector<std::uint8_t>& bytes, std::size_t offset, std::uint16_t value)
{
    bytes[offset] = static_cast<std::uint8_t>(value & 0xFFu);
    bytes[offset + 1] = static_cast<std::uint8_t>(value >> 8);
}

std::vector<std::uint8_t> zeroed(std::size_t size)
{
    return std::vector<std::uint8_t>(size, 0);
}

std::vector<std::uint8_t> hello_payload()
{
    link::Hello hello;
    hello.proto_ver_major = 2;
    hello.proto_ver_minor = 0;
    hello.device_type = 1;
    hello.fw_version = {0, 1, 0};
    hello.git_short = 0x1234ABCD;
    hello.capabilities = std::uint64_t{1} << 1;
    hello.heartbeat_period_ms = 20;
    hello.max_frame_bytes = 512;
    return link::encode_hello_payload(hello);
}

std::vector<std::uint8_t> hello_ack_payload()
{
    link::HelloAck ack;
    ack.acked_msg_seq = 7;
    ack.negotiated_major = 2;
    ack.status = 0;
    ack.heartbeat_period_ms = 20;
    return link::encode_hello_ack_payload(ack);
}

std::vector<std::uint8_t> ack_payload()
{
    link::Ack ack;
    ack.acked_msg_type = 0x20;
    ack.acked_msg_seq = 515;
    ack.ack_state = 1;
    ack.error_code = 0;
    return link::encode_ack_payload(ack);
}

std::vector<std::uint8_t> error_payload(const std::string& detail)
{
    link::ErrorMessage error;
    error.error_code = 2;  // LENGTH_MISMATCH
    error.detail.assign(detail.begin(), detail.end());
    return link::encode_error_payload(error);
}

std::vector<std::uint8_t> status_payload(std::size_t size)
{
    std::vector<std::uint8_t> payload = zeroed(size);
    // 核心 28 B：uptime_ms(0..3)、control_mode(4)、control_source(5)、safety_state(6)、
    // reserved(7)、link_state(8)……诊断尾部 24 B 从 offset 28 起。
    payload[4] = 7;  // REMOTE / CONTROL_MODE 上限
    payload[5] = 2;
    payload[6] = 1;
    if (size >= kStatusFull) {
        write_u16_le(payload, 28 + 0, 1000);   // rx_ok
        write_u16_le(payload, 28 + 2, 2000);   // tx_ok
        payload[28 + 12] = 7;                 // queue_depth 上限
    }
    return payload;
}

std::vector<std::uint8_t> control_payload(std::size_t size)
{
    std::vector<std::uint8_t> payload = zeroed(size);
    write_u16_le(payload, 2, 2);  // control_source
    payload[4] = 2;               // control_mode
    write_u16_le(payload, 6, 0x0002);  // flags：云台
    write_f32_le(payload, 20, -3.0f);  // gimbal_yaw
    write_f32_le(payload, 24, 0.125f); // gimbal_pitch
    payload[45] = 30;             // validity_hint_ms
    return payload;
}

std::vector<std::uint8_t> attitude_payload()
{
    std::vector<std::uint8_t> payload = zeroed(kGimbalMin);
    write_f32_le(payload, 4, 0.5f);
    write_f32_le(payload, 8, -0.5f);
    write_f32_le(payload, 12, 0.5f);
    write_f32_le(payload, 16, 0.5f);
    write_f32_le(payload, 20, 0.125f);
    write_f32_le(payload, 24, -2.5f);
    write_f32_le(payload, 28, 3.0f);
    payload[32] = 1;  // imu_state = READY
    payload[33] = 1;  // ATTITUDE_VALID
    return payload;
}

// 期望「被拒」的样本就是「对端违约」的样本，按 §7.2 接收方不得原样回放，
// 所以测试直接用编码器构造 -> 捕获异常 -> 改写为原始帧；本 flag 表达这一点。
struct MessageCase {
    bool encoder_rejects = false;
    const char* name;
    std::uint8_t type;
    std::uint8_t flags;
    std::vector<std::uint8_t> payload;
    bool expected_valid;
};

// 重新计算尾 4 字节 CRC：表里所有变体都以「把整帧交给 decode_frame」的方式验证。
std::vector<std::uint8_t> finalize(std::vector<std::uint8_t> frame)
{
    const std::uint32_t crc = link::crc32_iso_hdlc(frame.data(), frame.size() - 4);
    for (unsigned index = 0; index < 4; ++index) {
        frame[frame.size() - 4 + index] = static_cast<std::uint8_t>(crc >> (8 * index));
    }
    return frame;
}

std::vector<std::uint8_t> frame_of(const MessageCase& item)
{
    link::RoboLinkSlot slot;
    slot.type = item.type;
    slot.flags = item.flags;
    slot.sequence = 1;
    slot.payload = item.payload;
    return finalize(link::encode_single_slot_frame(7, 1000, slot));
}

// 期望被拒的样本用「帧头 + 槽位 + 原始载荷」手工组帧（编码器本身就会拒绝它们）。
std::vector<std::uint8_t> raw_frame_of(const MessageCase& item)
{
    const std::size_t frame_size = 14 + 6 + item.payload.size() + 4;
    std::vector<std::uint8_t> frame(frame_size, 0);
    frame[0] = 0xD3;
    frame[1] = 0x91;
    frame[2] = 0x02;  // VERSION
    frame[6] = 7;     // FRAME_SEQ
    frame[8] = 0xE8;  // TIMESTAMP_US = 1000
    frame[9] = 0x03;
    frame[12] = 1;    // SLOT_COUNT
    frame[14] = item.type;
    frame[15] = item.flags;
    frame[16] = 1;    // SLOT_SEQ
    frame[18] = static_cast<std::uint8_t>(item.payload.size() & 0xFFu);
    frame[19] = static_cast<std::uint8_t>(item.payload.size() >> 8);
    std::copy(item.payload.begin(), item.payload.end(), frame.begin() + 20);
    frame[4] = static_cast<std::uint8_t>(frame_size & 0xFFu);
    frame[5] = static_cast<std::uint8_t>(frame_size >> 8);
    return finalize(frame);
}

std::vector<MessageCase> message_matrix()
{
    std::vector<MessageCase> cases;
    const auto add = [&cases](const char* name, std::uint8_t type, std::uint8_t flags,
                              std::vector<std::uint8_t> payload, bool valid) {
        cases.push_back({false, name, type, flags, std::move(payload), valid});
    };
    // 编码器会拒绝的样本（长度 / 标志 / 消息体违约）：先收齐，finalize 时各自建模。
    const auto add_raw = [&cases](const char* name, std::uint8_t type, std::uint8_t flags,
                                  std::vector<std::uint8_t> payload) {
        cases.push_back({true, name, type, flags, std::move(payload), false});
    };

    // ---- HELLO（0x01）：最小 26 B；超长尾部忽略（§7.1）----
    add("hello_exact_26", 0x01, kFlagsEvent, hello_payload(), true);
    {
        auto payload = hello_payload();
        payload.resize(40, 0xAA);  // §7.1：超长尾部忽略
        add("hello_extended_40_ignored", 0x01, kFlagsEvent, payload, true);
    }
    {
        auto payload = hello_payload();
        payload.resize(25);
        add_raw("hello_truncated_25", 0x01, kFlagsEvent, payload);
    }
    {
        auto payload = hello_payload();
        payload[2] = 2;  // device_type ∈ {0,1}
        add_raw("hello_device_type_2", 0x01, kFlagsEvent, payload);
    }
    {
        auto payload = hello_payload();
        write_u16_le(payload, 20, 95);  // max_frame_bytes ≥ 96
        add_raw("hello_max_frame_95", 0x01, kFlagsEvent, payload);
    }
    {
        auto payload = hello_payload();
        write_u16_le(payload, 20, 2049);  // max_frame_bytes ≤ 512
        add_raw("hello_max_frame_2049", 0x01, kFlagsEvent, payload);
    }
    {
        auto payload = hello_payload();
        write_u16_le(payload, 18, 0);  // period 0 按 50，合法
        add("hello_period_0_defaults_50", 0x01, kFlagsEvent, payload, true);
    }
    {
        auto payload = hello_payload();
        payload[0] = 1;  // 大版本不一致是协商内容，不是载荷错误
        add("hello_major_1_negotiable", 0x01, kFlagsEvent, payload, true);
    }
    add_raw("hello_wrong_class_flags", 0x01, kFlagsState, hello_payload());

    // ---- HELLO_ACK（0x02）：最小 8 B ----
    add("hello_ack_exact_8", 0x02, kFlagsEventResponse, hello_ack_payload(), true);
    {
        auto payload = hello_ack_payload();
        payload.resize(7);
        add_raw("hello_ack_truncated_7", 0x02, kFlagsEventResponse, payload);
    }
    {
        auto payload = hello_ack_payload();
        payload[3] = 3;  // status ∈ {0,1,2}
        add_raw("hello_ack_status_3", 0x02, kFlagsEventResponse, payload);
    }
    {
        auto payload = hello_ack_payload();
        write_u16_le(payload, 6, 1);  // reserved ∈ 0
        add_raw("hello_ack_reserved_nonzero", 0x02, kFlagsEventResponse, payload);
    }

    // ---- HEARTBEAT（0x03）：精确 0 B ----
    add("heartbeat_zero", 0x03, kFlagsState, {}, true);
    add_raw("heartbeat_nonempty", 0x03, kFlagsState, zeroed(1));

    // ---- ACK（0x04）：最小 7 B ----
    add("ack_exact_7", 0x04, kFlagsStateResponse, ack_payload(), true);
    add_raw("ack_empty_payload", 0x04, kFlagsStateResponse, zeroed(0));
    {
        auto payload = ack_payload();
        payload.resize(6);
        add_raw("ack_truncated_6", 0x04, kFlagsStateResponse, payload);
    }
    {
        auto payload = ack_payload();
        payload[3] = 4;  // ack_state ∈ {0..3}
        add_raw("ack_state_4", 0x04, kFlagsStateResponse, payload);
    }
    {
        auto payload = ack_payload();
        write_u16_le(payload, 4, 6);  // §4.5 错误码白名单 {0..5}
        add_raw("ack_error_code_6", 0x04, kFlagsStateResponse, payload);
    }
    {
        auto payload = ack_payload();
        payload[6] = 1;  // reserved ∈ 0
        add_raw("ack_reserved_nonzero", 0x04, kFlagsStateResponse, payload);
    }
    add_raw("ack_with_event_flags", 0x04, kFlagsEvent, ack_payload());

    // ---- ERROR（0x05）：2 ≤ N ≤ 66；错误码白名单 ----
    add("error_no_detail_2", 0x05, kFlagsEvent, error_payload(""), true);
    {
        auto payload = error_payload("len");
        payload.resize(66, 'x');  // 2 + 64，detail 上限
        write_u16_le(payload, 0, 2);
        add("error_max_66", 0x05, kFlagsEvent, payload, true);
    }
    {
        auto payload = error_payload("");
        payload.resize(67, 'x');
        write_u16_le(payload, 0, 2);
        add_raw("error_67_too_long", 0x05, kFlagsEvent, payload);
    }
    add_raw("error_short_1", 0x05, kFlagsEvent, zeroed(1));
    {
        auto payload = error_payload("len");
        write_u16_le(payload, 0, 6);  // §4.5 错误码白名单 {0..5}
        add_raw("error_code_6", 0x05, kFlagsEvent, payload);
    }
    add_raw("error_with_state_flags", 0x05, kFlagsState, error_payload("len"));

    // ---- SYSTEM_STATUS（0x10）：核心 28 B，带诊断 52 B，超长尾部忽略 ----
    add("status_core_28", 0x10, kFlagsState, status_payload(kStatusMin), true);
    add("status_full_52", 0x10, kFlagsState, status_payload(kStatusFull), true);
    add("status_full_60_tail_ignored", 0x10, kFlagsState, status_payload(60), true);
    {
        auto payload = status_payload(kStatusMin);
        payload.resize(27);
        add_raw("status_truncated_27", 0x10, kFlagsState, payload);
    }
    {
        auto payload = status_payload(kStatusMin);
        payload[7] = 1;  // §4.6 offset 7 reserved 非 0 拒收（m00094 Q4=B）
        add_raw("status_reserved_byte7", 0x10, kFlagsState, payload);
    }
    {
        auto payload = status_payload(kStatusFull);
        payload[28 + 1] = 0x80;  // 诊断尾部不做字节级约束
        add("status_diagnostic_tail_any_bytes", 0x10, kFlagsState, payload, true);
    }
    {
        auto payload = status_payload(kStatusFull);
        payload[23] = 0x55;  // 旧实现的额外保留位拒收已按协议放宽（B5-6）
        add("status_tail_reserved_relaxed", 0x10, kFlagsState, payload, true);
    }
    {
        auto payload = status_payload(kStatusFull);
        payload[22] = 9;  // 未知枚举映射而不是拒收（B5-6）
        add("status_unknown_enum_mapped", 0x10, kFlagsState, payload, true);
    }
    add_raw("status_with_latest_flags", 0x10, kFlagsLatest, status_payload(kStatusMin));

    // ---- CONTROL_SNAPSHOT（0x20）：最小 48 B；固件扩展 56 B 仍接受（B5-1）----
    add("control_exact_48", 0x20, kFlagsLatest, control_payload(kControlMin), true);
    {
        auto payload = control_payload(56);
        write_f32_le(payload, 48, 1.0f);  // 固件 pc_control_extended 的扩展字节
        add("control_extended_56", 0x20, kFlagsLatest, payload, true);
    }
    {
        auto payload = control_payload(kControlMin);
        payload.resize(47);
        add_raw("control_truncated_47", 0x20, kFlagsLatest, payload);
    }
    {
        auto payload = control_payload(kControlMin);
        write_u16_le(payload, 6, 0x0010);  // flags 已知位掩码 0x000F
        add_raw("control_reserved_flag_bit", 0x20, kFlagsLatest, payload);
    }
    {
        auto payload = control_payload(kControlMin);
        write_u16_le(payload, 46, 1);  // §4.7 offset 46 保留位
        add_raw("control_reserved_tail", 0x20, kFlagsLatest, payload);
    }
    {
        auto payload = control_payload(kControlMin);
        write_f32_le(payload, 20, std::numeric_limits<float>::quiet_NaN());
        add_raw("control_nan_in_enabled_subsystem", 0x20, kFlagsLatest, payload);
    }
    {
        auto payload = control_payload(kControlMin);
        write_f32_le(payload, 8, std::numeric_limits<float>::infinity());
        add("control_inf_in_disabled_subsystem_ignored", 0x20, kFlagsLatest, payload, true);
    }
    add_raw("control_with_latest_response_flags", 0x20, kFlagsStateResponse,
            control_payload(kControlMin));

    // ---- GIMBAL_ATTITUDE（0x30）：最小 36 B ----
    add("attitude_exact_36", 0x30, kFlagsState, attitude_payload(), true);
    {
        auto payload = attitude_payload();
        payload[33] = 0;  // ATTITUDE_VALID=0：四元数内容无约束
        write_f32_le(payload, 4, std::numeric_limits<float>::quiet_NaN());
        add("attitude_invalid_quaternion_ignored", 0x30, kFlagsState, payload, true);
    }
    {
        auto payload = attitude_payload();
        write_f32_le(payload, 4, std::numeric_limits<float>::quiet_NaN());
        add_raw("attitude_nan_when_valid", 0x30, kFlagsState, payload);
    }
    {
        auto payload = attitude_payload();
        write_f32_le(payload, 4, 0.0f);
        write_f32_le(payload, 8, 0.0f);
        write_f32_le(payload, 12, 0.0f);
        write_f32_le(payload, 16, 0.0f);
        add_raw("attitude_zero_norm_when_valid", 0x30, kFlagsState, payload);
    }
    {
        auto payload = attitude_payload();
        payload.resize(35);
        add_raw("attitude_truncated_35", 0x30, kFlagsState, payload);
    }
    add_raw("attitude_with_event_flags", 0x30, kFlagsEvent, attitude_payload());

    // ---- 未注册消息类型：§7.1 接收方不得把未知类型当状态 ----
    add_raw("unknown_type_0x40", 0x40, kFlagsState, zeroed(4));
    return cases;
}

}  // 匿名命名空间

// B5-1 + B5-2：载荷长度、保留位、枚举白名单、非有限浮点。两侧都必须覆盖。
TEST(RoboLinkValidationMatrix, MessageLayerAcceptAndReject)
{
    const auto cases = message_matrix();
    ASSERT_GE(cases.size(), 50u);
    unsigned accepted = 0;
    unsigned rejected = 0;
    for (const auto& item : cases) {
        std::vector<std::uint8_t> frame;
        if (item.encoder_rejects) {
            frame = raw_frame_of(item);
            {
                // 违约样本必须真的被编码器拒绝，否则说明两侧共用校验里漏了这一条。
                link::RoboLinkSlot slot;
                slot.type = item.type;
                slot.flags = item.flags;
                slot.sequence = 1;
                slot.payload = item.payload;
                bool threw = false;
                try {
                    link::encode_single_slot_frame(7, 1000, slot);
                } catch (const std::invalid_argument&) {
                    threw = true;
                }
                EXPECT_TRUE(threw) << item.name;
            }
        } else {
            try {
                frame = frame_of(item);
            } catch (const std::exception& error) {
                ADD_FAILURE() << item.name << " 编码器拒绝了应受样本: " << error.what();
                continue;
            }
        }
        const auto decoded = link::decode_frame(frame);
        if (item.expected_valid) {
            ++accepted;
            EXPECT_TRUE(decoded.has_value()) << "应受样本被拒收: " << item.name;
            if (decoded) {
                ASSERT_EQ(decoded->size(), 1u);
                EXPECT_EQ((*decoded)[0].payload.size(), item.payload.size()) << item.name;
            }
            // 编码侧同样要接受：encode_single_slot_frame 复用同一套长度/标志/消息体校验。
            EXPECT_EQ(frame_of(item), frame) << item.name;
        } else {
            ++rejected;
            EXPECT_FALSE(decoded.has_value()) << "应拒样本被接受: " << item.name;
        }
    }
    EXPECT_GE(accepted, 20u);
    EXPECT_GE(rejected, 25u);
}

// B5-1：§7.1 超长字段必须按「截断读取」而不是拒收；对 0x10 带诊断尾部同样成立。
TEST(RoboLinkValidationMatrix, LongestAcceptablePayloadPerTypeIsEnough)
{
    for (const auto& item : message_matrix()) {
        if (!item.expected_valid) continue;
        // HEARTBEAT 结构上为 0 B，ERROR 有 66 B 上限：追加尾部会变成非法长度，单列在矩阵里。
        if (item.type == 0x03 || item.type == 0x05) continue;
        // 在合法样本上追加 100 B 尾随数据，仍是合法帧（§7.1 超长字段忽略）。
        auto payload = item.payload;
        payload.resize(payload.size() + 100, 0x5A);
        link::RoboLinkSlot slot;
        slot.type = item.type;
        slot.flags = item.flags;
        slot.sequence = 1;
        slot.payload = payload;
        std::vector<std::uint8_t> frame;
        try {
            frame = finalize(link::encode_single_slot_frame(7, 1000, slot));
        } catch (const std::exception& error) {
            ADD_FAILURE() << item.name << " 追加尾部后编码器拒绝: " << error.what();
            continue;
        }
        EXPECT_TRUE(link::decode_frame(frame).has_value())
            << "追加尾部后被拒: " << item.name;
    }
}

// B5-2：帧层与槽位层拒收（与 B5-1/B5-2 的消息体层分开留痕）。
TEST(RoboLinkValidationMatrix, FrameAndSlotLayerAcceptAndReject)
{
    link::RoboLinkSlot slot;
    slot.type = 0x30;
    slot.flags = kFlagsState;
    slot.sequence = 1;
    slot.payload = attitude_payload();
    const auto good = finalize(link::encode_single_slot_frame(7, 1000, slot));
    EXPECT_TRUE(link::decode_frame(good).has_value());

    {
        auto frame = good;
        frame[0] = 0xD2;  // §2 MAGIC 0xD391
        EXPECT_FALSE(link::decode_frame(frame).has_value()) << "magic 错";
    }
    {
        auto frame = good;
        frame[2] = 1;  // §2 VERSION=2
        EXPECT_FALSE(link::decode_frame(frame).has_value()) << "版本错";
    }
    {
        auto frame = good;
        frame[3] = 0x04;  // FRAME_FLAGS 只有 bit0/bit1
        EXPECT_FALSE(link::decode_frame(frame).has_value()) << "帧标志保留位";
    }
    {
        auto frame = good;
        frame[frame.size() - 1] ^= 0xFF;  // CRC
        EXPECT_FALSE(link::decode_frame(frame).has_value()) << "CRC 错";
    }
    {
        auto frame = good;
        frame[13] = 1;  // §2 reserved
        EXPECT_FALSE(link::decode_frame(frame).has_value()) << "帧头保留字节";
    }
    {
        auto frame = good;
        frame[12] = 2;  // SLOT_COUNT 与实有槽位数不符（无 CRC 重算，帧长度对不上）
        EXPECT_FALSE(link::decode_frame(frame).has_value()) << "槽位数错";
    }
    {
        auto frame = good;
        frame[14] = 0x40;  // 未注册槽位类型
        frame = finalize(frame);
        EXPECT_FALSE(link::decode_frame(frame).has_value()) << "未知槽位类型";
    }
    {
        auto frame = good;
        frame[15] = 0x01;  // 0x30 只允许状态标志 0x00
        frame = finalize(frame);
        EXPECT_FALSE(link::decode_frame(frame).has_value()) << "槽位标志与消息类不符";
    }
}

// B5-2：NaN/Inf 只对「启用」的子系统生效（Q1=A），不被误推广到所有浮点。
TEST(RoboLinkValidationMatrix, NonFiniteOnlyRejectedForEnabledSubsystems)
{
    for (std::uint16_t flags = 0; flags < 4; ++flags) {
        link::ControlSnapshot control;
        control.flags = flags;
        control.chassis_vx = std::numeric_limits<float>::quiet_NaN();
        control.gimbal_yaw_rate = std::numeric_limits<float>::infinity();
        control.gimbal_yaw_rad = std::numeric_limits<float>::quiet_NaN();
        control.gimbal_pitch_rad = std::numeric_limits<float>::infinity();
        const bool enabled_and_nonfinite =
            ((flags & 0x0001u) != 0) || ((flags & 0x0002u) != 0);
        if (enabled_and_nonfinite) {
            EXPECT_THROW(link::encode_control_snapshot_payload(control),
                         std::invalid_argument)
                << "flags=" << flags;
        } else {
            // 预期：位为 0 的子系统字段即使是非有限值也不参与校验（m00094 Q1=A）。
        link::ControlSnapshot expected_rejected_only_when_enabled;
        (void)expected_rejected_only_when_enabled;
        try {
            link::encode_control_snapshot_payload(control);
        } catch (const std::exception& error) {
            ADD_FAILURE() << "flags=" << flags << " 不应抛异常: " << error.what();
        }
        }
    }
}
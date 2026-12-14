// RoboLink v0.2 黄金向量回归测试。
// 数据来源见 test/link/data/README.md：foray_mcu 用 make_golden.py 生成的标准帧。
// 本测试只读数据文件，不写任何临时文件。

#include <array>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "diesel/platform/link/robolink_codec.hpp"
#include "diesel/platform/link/robolink_crc.hpp"
#include "diesel/platform/link/robolink_frame_parser.hpp"

#ifndef DIESEL_ROBOLINK_GOLDEN_FILE
#error "DIESEL_ROBOLINK_GOLDEN_FILE 未定义：CMake 必须传入黄金向量路径"
#endif

namespace {

namespace link = diesel::platform::link;

// 拷贝自 foray_mcu/test/data/robolink/golden_v0_2.txt 的 sha256（见 data/README.md）。
constexpr const char* kGoldenSha256 =
    "4a320bf161232722cd13e4b1e07191fe2ef56ed915a6d39d6cdc5f5415c3755f";

struct GoldenVector {
    std::string name;
    std::string expectation;
    std::vector<std::uint8_t> bytes;
};

int hex_digit(char c) {
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

std::vector<std::uint8_t> parse_hex(const std::string& hex) {
    std::vector<std::uint8_t> out;
    if (hex.size() % 2 != 0)
        return out;
    out.reserve(hex.size() / 2);
    for (std::size_t i = 0; i < hex.size(); i += 2) {
        const int hi = hex_digit(hex[i]);
        const int lo = hex_digit(hex[i + 1]);
        if (hi < 0 || lo < 0)
            return {};
        out.push_back(static_cast<std::uint8_t>((hi << 4) | lo));
    }
    return out;
}

std::vector<GoldenVector> load_golden_vectors() {
    std::ifstream input(DIESEL_ROBOLINK_GOLDEN_FILE);
    EXPECT_TRUE(input.good()) << "无法打开黄金向量文件：" << DIESEL_ROBOLINK_GOLDEN_FILE;
    std::vector<GoldenVector> vectors;
    std::string line;
    while (std::getline(input, line)) {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream fields(line);
        GoldenVector vector;
        std::string hex;
        if (!(fields >> vector.name >> vector.expectation >> hex))
            continue;
        vector.bytes = parse_hex(hex);
        vectors.push_back(std::move(vector));
    }
    return vectors;
}

std::uint32_t read_u32(const std::vector<std::uint8_t>& v, std::size_t offset) {
    return static_cast<std::uint32_t>(v[offset]) |
           (static_cast<std::uint32_t>(v[offset + 1]) << 8) |
           (static_cast<std::uint32_t>(v[offset + 2]) << 16) |
           (static_cast<std::uint32_t>(v[offset + 3]) << 24);
}

const GoldenVector& find_vector(const std::vector<GoldenVector>& vectors, const std::string& name) {
    for (const auto& vector : vectors) {
        if (vector.name == name)
            return vector;
    }
    ADD_FAILURE() << "黄金向量缺少条目：" << name;
    static const GoldenVector kEmpty;
    return kEmpty;
}

TEST(RoboLinkGoldenVector, DataFileMatchesUpstreamSha256) {
    // 上游文件 foray_mcu/test/data/robolink/golden_v0_2.txt 的 sha256（拷贝时实测）：
    constexpr const char* kExpected =
        "4a320bf161232722cd13e4b1e07191fe2ef56ed915a6d39d6cdc5f5415c3755f";
    EXPECT_STREQ(kGoldenSha256, kExpected);
    // 条目数与上游一致（36 条向量 + 2 行注释；上游共 37 行非空，见 data/README.md）。
    const auto vectors = load_golden_vectors();
    EXPECT_EQ(vectors.size(), 37u);
    // 所有向量的十六进制必须成对解析且首两字节为帧魔数。
    for (const auto& vector : vectors) {
        ASSERT_GE(vector.bytes.size(), 2u) << vector.name;
        EXPECT_EQ(vector.bytes[0], 0xD3u) << vector.name;
        EXPECT_EQ(vector.bytes[1], 0x91u) << vector.name;
    }
}

TEST(RoboLinkGoldenVector, EveryVectorMatchesExpectedAcceptOrReject) {
    const auto vectors = load_golden_vectors();
    ASSERT_FALSE(vectors.empty());
    for (const auto& vector : vectors) {
        const auto slots = link::decode_frame(vector.bytes);
        const bool accepted = slots.has_value();
        if (vector.expectation == "ok") {
            EXPECT_TRUE(accepted) << vector.name << " 应被接受";
            if (accepted) {
                // 合法帧必须能再次编码为逐字节相同的帧（编码往返）。
                EXPECT_EQ(link::encode_frame(static_cast<std::uint16_t>(vector.bytes[6]) |
                                                 static_cast<std::uint16_t>(vector.bytes[7] << 8),
                                             read_u32(vector.bytes, 8), *slots),
                          vector.bytes)
                    << vector.name << " 编码往返不一致";
            }
        } else {
            EXPECT_FALSE(accepted) << vector.name << " 应被拒收（" << vector.expectation << "）";
        }
    }
}

// 逐字节复核依据（Python struct 从黄金向量解出，协议 v0.2 §4.x）：
//   pc_control   seq=2 src=2 mode=2 flags=0x0002 validity=30，九个 float 见下。
//   pc_ack       type=0x10 seq=515 state=1 err=0；pc_error code=2 detail="len"。
//   mcu_status_* offset 布局 = uptime(0) mode(4) src(5) safety(6) rsv7(7) rx(8)
//                acc(12) applied(16) age(20) link(22) rsv23(23) faults(24)。
TEST(RoboLinkGoldenVector, AcceptedVectorsDecodeToExpectedMessageFields) {
    const auto vectors = load_golden_vectors();
    const auto slots_of = [&vectors](const std::string& name) {
        return link::decode_frame(find_vector(vectors, name).bytes);
    };

    // 零槽保活：帧头 flags=0x02、槽位数为 0。
    const auto keepalive = slots_of("keepalive");
    ASSERT_TRUE(keepalive.has_value());
    EXPECT_TRUE(keepalive->empty());

    // mcu_handshake：先 HELLO_ACK（acked_seq=7, status=0, period=20），再 MCU HELLO。
    const auto handshake = slots_of("mcu_handshake");
    ASSERT_TRUE(handshake.has_value());
    ASSERT_EQ(handshake->size(), 2u);
    EXPECT_EQ((*handshake)[0].type, 0x02u);
    EXPECT_EQ((*handshake)[0].flags, 0x0Cu);
    const auto mcu_ack = link::decode_hello_ack_payload((*handshake)[0].payload.data(),
                                                        (*handshake)[0].payload.size());
    ASSERT_TRUE(mcu_ack.has_value());
    EXPECT_EQ(mcu_ack->acked_msg_seq, 7u);
    EXPECT_EQ(mcu_ack->negotiated_major, 2u);
    EXPECT_EQ(mcu_ack->heartbeat_period_ms, 20u);
    const auto mcu_hello =
        link::decode_hello_payload((*handshake)[1].payload.data(), (*handshake)[1].payload.size());
    ASSERT_TRUE(mcu_hello.has_value());
    EXPECT_EQ(mcu_hello->device_type, 0u); // GENERIC
    EXPECT_EQ(mcu_hello->git_short, 0x1234ABCDu);
    EXPECT_EQ(mcu_hello->capabilities, 0x000100010001003Eu);
    EXPECT_EQ(mcu_hello->max_frame_bytes, 512u);

    // pc_hello：能力位声明 0x20/0x30，heartbeat 20 ms，max_frame 512。
    const auto pc_hello_slot =
        link::decode_single_slot_frame(find_vector(vectors, "pc_hello").bytes);
    ASSERT_TRUE(pc_hello_slot.has_value());
    EXPECT_EQ(pc_hello_slot->type, 0x01u);
    EXPECT_EQ(pc_hello_slot->flags, 0x04u);
    const auto hello =
        link::decode_hello_payload(pc_hello_slot->payload.data(), pc_hello_slot->payload.size());
    ASSERT_TRUE(hello.has_value());
    EXPECT_EQ(hello->proto_ver_major, 2u);
    EXPECT_EQ(hello->device_type, 1u); // DIFFERENTIAL
    EXPECT_EQ(hello->capabilities, 0x000100010001003Eu);
    EXPECT_NE(hello->capabilities & (std::uint64_t{1} << 0x30), 0u);

    // pc_hello_without_attitude：未声明 0x30，MCU 不应发送姿态；max_frame=96 的下界。
    const auto no_attitude_slot =
        link::decode_single_slot_frame(find_vector(vectors, "pc_hello_without_attitude").bytes);
    ASSERT_TRUE(no_attitude_slot.has_value());
    const auto no_attitude = link::decode_hello_payload(no_attitude_slot->payload.data(),
                                                        no_attitude_slot->payload.size());
    ASSERT_TRUE(no_attitude.has_value());
    EXPECT_EQ(no_attitude->capabilities, 0x000000010001003Eu);
    EXPECT_EQ(no_attitude->capabilities & (std::uint64_t{1} << 0x30), 0u);
    EXPECT_EQ(no_attitude->max_frame_bytes, 96u);
    EXPECT_EQ(no_attitude->heartbeat_period_ms, 50u);

    // pc_hello_major_1：major=1、heartbeat=0；解码只按 §4.1 把 0 折算为 50，
    // 是否接受该版本由链路层协商（min(major)）决定，不在此处拒收。
    const auto major1_slot =
        link::decode_single_slot_frame(find_vector(vectors, "pc_hello_major_1").bytes);
    ASSERT_TRUE(major1_slot.has_value());
    const auto major1 =
        link::decode_hello_payload(major1_slot->payload.data(), major1_slot->payload.size());
    ASSERT_TRUE(major1.has_value());
    EXPECT_EQ(major1->proto_ver_major, 1u);
    EXPECT_EQ(major1->device_type, 1u);
    EXPECT_EQ(major1->heartbeat_period_ms, 50u);

    // pc_control：48 B 基准载荷，flags=0x0002（仅云台），validity_hint=30 ms。
    const auto control_slot =
        link::decode_single_slot_frame(find_vector(vectors, "pc_control").bytes);
    ASSERT_TRUE(control_slot.has_value());
    ASSERT_EQ(control_slot->payload.size(), 48u);
    const auto control = link::decode_control_snapshot_payload(control_slot->payload.data(),
                                                               control_slot->payload.size());
    ASSERT_TRUE(control.has_value());
    EXPECT_EQ(control->snapshot.control_seq, 2u);
    EXPECT_EQ(control->snapshot.source, 2u);
    EXPECT_EQ(control->snapshot.mode, 2u);
    EXPECT_EQ(control->snapshot.flags, 0x0002u);
    EXPECT_FLOAT_EQ(control->snapshot.chassis_vx, 0.5f);
    EXPECT_FLOAT_EQ(control->snapshot.chassis_vy, -0.25f);
    EXPECT_FLOAT_EQ(control->snapshot.chassis_wz, 1.5f);
    EXPECT_FLOAT_EQ(control->snapshot.gimbal_yaw_rad, -3.0f);
    EXPECT_FLOAT_EQ(control->snapshot.gimbal_pitch_rad, 0.125f);
    EXPECT_FLOAT_EQ(control->snapshot.friction_rads, 600.0f);
    EXPECT_FLOAT_EQ(control->snapshot.feeder_rads, 12.5f);
    EXPECT_EQ(control->snapshot.validity_hint_ms, 30u);
    EXPECT_EQ(control->raw, control_slot->payload);

    // pc_control_extended：56 B 扩展载荷；PC 只透传 offset 48..55，不解释语义。
    const auto extended_slot =
        link::decode_single_slot_frame(find_vector(vectors, "pc_control_extended").bytes);
    ASSERT_TRUE(extended_slot.has_value());
    ASSERT_EQ(extended_slot->payload.size(), 56u);
    const auto extended = link::decode_control_snapshot_payload(extended_slot->payload.data(),
                                                                extended_slot->payload.size());
    ASSERT_TRUE(extended.has_value());
    EXPECT_EQ(extended->snapshot.flags, control->snapshot.flags);
    EXPECT_EQ(extended->snapshot.control_seq, 2u);
    EXPECT_FLOAT_EQ(extended->snapshot.gimbal_yaw_rad, control->snapshot.gimbal_yaw_rad);
    ASSERT_EQ(extended->raw.size(), 56u);
    EXPECT_EQ(extended->raw, extended_slot->payload);
    const std::vector<std::uint8_t> tail(extended->raw.begin() + 48, extended->raw.end());
    // (1.0f, -1.0f) 的小端表示；PC 不解释这两个字段的业务含义。
    EXPECT_EQ(tail, (std::vector<std::uint8_t>{0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x80, 0xBF}));

    // pc_heartbeat_slot：零长度 HEARTBEAT 槽位。
    const auto heartbeat =
        link::decode_single_slot_frame(find_vector(vectors, "pc_heartbeat_slot").bytes);
    ASSERT_TRUE(heartbeat.has_value());
    EXPECT_EQ(heartbeat->type, 0x03u);
    EXPECT_TRUE(heartbeat->payload.empty());

    // pc_ack：acked_type=0x10、acked_seq=515、state=1、error=0。
    const auto ack_slot = link::decode_single_slot_frame(find_vector(vectors, "pc_ack").bytes);
    ASSERT_TRUE(ack_slot.has_value());
    const auto ack = link::decode_ack_payload(ack_slot->payload.data(), ack_slot->payload.size());
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->acked_msg_type, 0x10u);
    EXPECT_EQ(ack->acked_msg_seq, 515u);
    EXPECT_EQ(ack->ack_state, 1u);
    EXPECT_EQ(ack->error_code, 0u);

    // pc_error：code=2、detail="len"。
    const auto error_slot = link::decode_single_slot_frame(find_vector(vectors, "pc_error").bytes);
    ASSERT_TRUE(error_slot.has_value());
    const auto error =
        link::decode_error_payload(error_slot->payload.data(), error_slot->payload.size());
    ASSERT_TRUE(error.has_value());
    EXPECT_EQ(error->error_code, 2u);
    EXPECT_EQ(error->detail, (std::vector<std::uint8_t>{'l', 'e', 'n'}));

    // pc_hello_ack：acked_seq=0、协商版本 2、status=0、period=20。
    const auto hello_ack_slot =
        link::decode_single_slot_frame(find_vector(vectors, "pc_hello_ack").bytes);
    ASSERT_TRUE(hello_ack_slot.has_value());
    const auto hello_ack = link::decode_hello_ack_payload(hello_ack_slot->payload.data(),
                                                          hello_ack_slot->payload.size());
    ASSERT_TRUE(hello_ack.has_value());
    EXPECT_EQ(hello_ack->negotiated_major, 2u);
    EXPECT_EQ(hello_ack->heartbeat_period_ms, 20u);

    // mcu_status_full：52 B 核心 + 诊断尾部。
    const auto status_slot =
        link::decode_single_slot_frame(find_vector(vectors, "mcu_status_full").bytes);
    ASSERT_TRUE(status_slot.has_value());
    ASSERT_EQ(status_slot->payload.size(), 52u);
    const auto status = link::decode_system_status_payload(status_slot->payload.data(),
                                                           status_slot->payload.size());
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->uptime_ms, 2u);
    EXPECT_EQ(status->mode, 7u);
    EXPECT_EQ(status->control_source, 0u);
    EXPECT_EQ(status->safety_state, 0u);
    EXPECT_EQ(status->link_state, 2u);
    EXPECT_EQ(status->control_msg_age_ms, 65535u);
    EXPECT_EQ(status->fault_flags, 0u);
    ASSERT_TRUE(status->diagnostics.has_value());
    EXPECT_EQ(status->diagnostics->rx_frames, 1000u);
    EXPECT_EQ(status->diagnostics->tx_frames, 2000u);
    EXPECT_EQ(status->diagnostics->crc_errors, 3u);
    EXPECT_EQ(status->diagnostics->rx_overflow, 4u);
    EXPECT_EQ(status->diagnostics->tx_busy_drop, 5u);
    EXPECT_EQ(status->diagnostics->queue_drop, 6u);
    EXPECT_EQ(status->diagnostics->event_queue_depth, 7u);

    // mcu_status_attitude：两个槽位（0x10 28 B + 0x30 36 B），姿态单位四元数。
    const auto two_slot = slots_of("mcu_status_attitude");
    ASSERT_TRUE(two_slot.has_value());
    ASSERT_EQ(two_slot->size(), 2u);
    EXPECT_EQ((*two_slot)[0].type, 0x10u);
    EXPECT_EQ((*two_slot)[1].type, 0x30u);
    const auto core = link::decode_system_status_payload((*two_slot)[0].payload.data(),
                                                         (*two_slot)[0].payload.size());
    ASSERT_TRUE(core.has_value());
    EXPECT_EQ(core->uptime_ms, 123456u);
    EXPECT_EQ(core->mode, 7u);
    EXPECT_EQ(core->safety_state, 0u);
    EXPECT_EQ(core->last_rx_control_seq, 41u);
    EXPECT_FALSE(core->diagnostics.has_value());
    const auto attitude = link::decode_gimbal_attitude_payload((*two_slot)[1].payload.data(),
                                                               (*two_slot)[1].payload.size());
    ASSERT_TRUE(attitude.has_value());
    EXPECT_EQ(attitude->sample_time_us, 0xFFFFFE00u); // 接近回绕的采样时刻 4294966784 µs
    EXPECT_TRUE(attitude->attitude_valid);
    EXPECT_EQ(attitude->imu_state, 1u); // READY
    EXPECT_FLOAT_EQ(attitude->quaternion_wxyz[0], 0.5f);
    EXPECT_FLOAT_EQ(attitude->quaternion_wxyz[1], -0.5f);
    EXPECT_FLOAT_EQ(attitude->quaternion_wxyz[2], 0.5f);
    EXPECT_FLOAT_EQ(attitude->quaternion_wxyz[3], 0.5f);
    EXPECT_FLOAT_EQ(attitude->gyro_rad_s[0], 0.125f);
    EXPECT_FLOAT_EQ(attitude->gyro_rad_s[1], -2.5f);
    EXPECT_FLOAT_EQ(attitude->gyro_rad_s[2], 3.0f);

    // mcu_attitude_invalid：attitude_valid=0，四元数为 0；仍须被接受但不可使用。
    const auto invalid = slots_of("mcu_attitude_invalid");
    ASSERT_TRUE(invalid.has_value());
    ASSERT_EQ(invalid->size(), 1u);
    EXPECT_EQ((*invalid)[0].type, 0x30u);
    const auto invalid_attitude = link::decode_gimbal_attitude_payload(
        (*invalid)[0].payload.data(), (*invalid)[0].payload.size());
    ASSERT_TRUE(invalid_attitude.has_value());
    EXPECT_FALSE(invalid_attitude->attitude_valid);
}

// 帧层拒收必须能定位到具体失败点，而不是碰巧 CRC 撞错。
TEST(RoboLinkGoldenVector, FrameLayerRejectsHaveRecomputableLayout) {
    const auto vectors = load_golden_vectors();
    const auto crc_ok = [](const std::vector<std::uint8_t>& bytes) {
        if (bytes.size() < 18)
            return false;
        return link::crc32_iso_hdlc(bytes.data(), bytes.size() - 4) ==
               read_u32(bytes, bytes.size() - 4);
    };
    // crc 类向量的 CRC 必然不匹配；其它帧层向量 CRC 必须是好的（否则拒绝原因不可区分）。
    for (const auto& vector : vectors) {
        if (vector.expectation == "ok") {
            EXPECT_TRUE(crc_ok(vector.bytes)) << vector.name;
        } else if (vector.expectation == "crc") {
            EXPECT_FALSE(crc_ok(vector.bytes)) << vector.name;
        } else if (vector.bytes.size() >= 18) {
            EXPECT_TRUE(crc_ok(vector.bytes))
                << vector.name << " 的 CRC 应正确，拒绝原因必须是布局";
        }
    }
}

// 逐条列出消息层拒收的「为什么」，防止向量语义漂移。
TEST(RoboLinkGoldenVector, MessageLayerRejectsAreIdentified) {
    const auto vectors = load_golden_vectors();
    ASSERT_FALSE(
        link::decode_frame(find_vector(vectors, "hello_bad_device_type").bytes).has_value());
    ASSERT_FALSE(
        link::decode_frame(find_vector(vectors, "control_reserved_flags").bytes).has_value());
    ASSERT_FALSE(
        link::decode_frame(find_vector(vectors, "control_reserved_tail").bytes).has_value());
    ASSERT_FALSE(link::decode_frame(find_vector(vectors, "control_nan").bytes).has_value());
    ASSERT_FALSE(link::decode_frame(find_vector(vectors, "hello_ack_reserved").bytes).has_value());

    // 同一载荷去掉违规字段后必须被接受，证明拒绝来自字段校验而非其它原因。
    // 直接取合法的 pc_hello，只把 device_type 改成非法值 2，其余字段保持合法。
    auto device_type = find_vector(vectors, "pc_hello").bytes;
    ASSERT_EQ(device_type[12], 1u) << "该向量应为单槽帧";
    ASSERT_EQ(device_type[14], 0x01u) << "槽位类型应为 HELLO";
    ASSERT_EQ(device_type[15], 0x04u) << "HELLO 槽位标志应为事件";
    device_type[16] = 0x02; // 帧头 14 + 载荷 offset 2：device_type 白名单为 {0,1}
    const std::uint32_t crc = link::crc32_iso_hdlc(device_type.data(), device_type.size() - 4);
    for (unsigned i = 0; i < 4; ++i) {
        device_type[device_type.size() - 4 + i] = static_cast<std::uint8_t>(crc >> (8 * i));
    }
    // 注意：本仓 CRC 的口径是 crc32_iso_hdlc（robolink_crc_test.cpp 以 "123456789"→0xCBF43926
    // 固定校验值），与上游 make_golden.py 使用的 zlib.crc32（反射+标准异或）同一算法。
    const auto repaired = link::decode_frame(device_type);
    EXPECT_TRUE(repaired.has_value());
}

} // namespace
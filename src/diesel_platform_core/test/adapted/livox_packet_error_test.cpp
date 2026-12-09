#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "diesel/platform/adapted/livox_packet_error.hpp"

namespace diesel::platform::adapted {
namespace {

/// @brief 点类型 → 每点字节数；未知类型返回 0 而不是猜一个步长。
TEST(AdaptedLivoxPacketError, PointSizeMatchesProtocol) {
    EXPECT_EQ(livox_packet::point_size(livox_packet::kDataTypeCartesianHigh), 14u);
    EXPECT_EQ(livox_packet::point_size(livox_packet::kDataTypeCartesianLow), 8u);
    EXPECT_EQ(livox_packet::point_size(livox_packet::kDataTypeSpherical), 10u);
    EXPECT_EQ(livox_packet::point_size(livox_packet::kDataTypeImu), 0u);
    EXPECT_EQ(livox_packet::point_size(livox_packet::kDataTypeDualEcho), 0u);
    EXPECT_EQ(livox_packet::point_size(0xFFu), 0u);
}

/// @brief 包类型归类：0x00 为 IMU，0x01/0x02/0x03 为点云，其余不支持。
TEST(AdaptedLivoxPacketError, PacketKindClassification) {
    EXPECT_EQ(livox_packet_kind(livox_packet::kDataTypeImu), LivoxPacketKind::kImu);
    EXPECT_EQ(livox_packet_kind(livox_packet::kDataTypeCartesianHigh),
              LivoxPacketKind::kPointCloud);
    EXPECT_EQ(livox_packet_kind(livox_packet::kDataTypeCartesianLow), LivoxPacketKind::kPointCloud);
    EXPECT_EQ(livox_packet_kind(livox_packet::kDataTypeSpherical), LivoxPacketKind::kPointCloud);
    EXPECT_EQ(livox_packet_kind(livox_packet::kDataTypeDualEcho), LivoxPacketKind::kUnsupported);
    EXPECT_EQ(livox_packet_kind(0xFFu), LivoxPacketKind::kUnsupported);
}

/// @brief 结构性问题一律归 `kFrameTooLarge`，驱动据此只丢包不计断链。
TEST(AdaptedLivoxPacketError, StructuralFailuresAreFrameTooLarge) {
    EXPECT_EQ(livox_short_packet().code, ErrorCode::kFrameTooLarge);
    EXPECT_EQ(livox_packet_exceeds_buffer().code, ErrorCode::kFrameTooLarge);
    EXPECT_EQ(livox_truncated_points().code, ErrorCode::kFrameTooLarge);
}

/**
 * @brief 带上下文字段的失败要保住原始字段值，不得只给错误码。
 *
 * `length` / `dot_num` / `data_type` 是现场定位协议问题的唯一线索。
 */
TEST(AdaptedLivoxPacketError, VendorFieldsArePreserved) {
    const auto length_error = livox_invalid_header_length(0x0012U);
    EXPECT_EQ(length_error.code, ErrorCode::kInvalidArgument);
    EXPECT_EQ(length_error.vendor_code, 0x0012);

    const auto buffer_error = livox_output_too_small(0x0064U);
    EXPECT_EQ(buffer_error.code, ErrorCode::kQueueFull);
    EXPECT_EQ(buffer_error.vendor_code, 0x0064);

    const auto type_error = livox_unsupported_data_type(0x11U);
    EXPECT_EQ(type_error.code, ErrorCode::kUnsupportedFormat);
    EXPECT_EQ(type_error.vendor_code, 0x11);
}

/// @brief 语义性失败的错误码分类：参数错 / 格式不支持不得混成 SDK 错误。
TEST(AdaptedLivoxPacketError, SemanticFailuresKeepCategorizedCodes) {
    EXPECT_EQ(livox_payload_point_mismatch().code, ErrorCode::kInvalidArgument);
    EXPECT_EQ(livox_invalid_imu_length().code, ErrorCode::kInvalidArgument);
    EXPECT_FALSE(livox_invalid_imu_length().ok());
}

/// @brief 有上下文语义的失败必须带非空消息，便于日志直接使用。
TEST(AdaptedLivoxPacketError, MessagesAreNonEmpty) {
    EXPECT_FALSE(livox_short_packet().message.empty());
    EXPECT_FALSE(livox_truncated_points().message.empty());
    EXPECT_FALSE(livox_unsupported_data_type(0x11U).message.empty());
}

/**
 * @brief 无上下文字段的失败不得顺手塞一个 vendor_code。
 *
 * 与上移前的驱动内实现逐位一致：这几个分支只给错误码与文案，
 * `vendor_code` 保持默认 0，drivers-reuse 对账时按此断言。
 */
TEST(AdaptedLivoxPacketError, ContextFreeFailuresLeaveVendorCodeZero) {
    for (const Error& error :
         {livox_short_packet(), livox_packet_exceeds_buffer(), livox_truncated_points(),
          livox_payload_point_mismatch(), livox_invalid_imu_length()}) {
        EXPECT_EQ(error.vendor_code, 0);
        EXPECT_FALSE(error.ok());
    }
}

/// @brief 上移后仍是逐分支可分类：同一失败在任何调用路径上给出同一个码。
TEST(AdaptedLivoxPacketError, ClassificationIsStableAcrossCalls) {
    const auto first = livox_output_too_small(0x0003U);
    const auto second = livox_output_too_small(0x0003U);
    EXPECT_EQ(first.code, second.code);
    EXPECT_EQ(first.vendor_code, second.vendor_code);
    EXPECT_EQ(static_cast<std::uint32_t>(first.vendor_code), 3U);
}

} // namespace
} // namespace diesel::platform::adapted
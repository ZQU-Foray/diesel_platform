#include "diesel/platform/adapted/livox_packet_error.hpp"

namespace diesel::platform::adapted {
namespace {

/// @brief 固定包头字节数（version 到 timestamp 共 40 B，见 Livox 通信协议）。
/// @note 与 `PacketHeader` 的线上布局一致，改协议时要一起改。
constexpr std::size_t kPacketHeaderBytes = 36;

} // namespace

namespace livox_packet {

std::size_t point_size(std::uint8_t data_type) noexcept {
    switch (data_type) {
    case kDataTypeCartesianHigh:
        return kHighPointBytes;
    case kDataTypeCartesianLow:
        return kLowPointBytes;
    case kDataTypeSpherical:
        return kSphericalPointBytes;
    default:
        return 0;
    }
}

} // namespace livox_packet

LivoxPacketKind livox_packet_kind(std::uint8_t data_type) noexcept {
    if (data_type == livox_packet::kDataTypeImu) {
        return LivoxPacketKind::kImu;
    }
    if (livox_packet::point_size(data_type) != 0) {
        return LivoxPacketKind::kPointCloud;
    }
    return LivoxPacketKind::kUnsupported;
}

Error livox_invalid_header_length(std::uint16_t length) {
    return make_error(ErrorCode::kInvalidArgument, "Livox 包头 length 字段非法",
                      static_cast<std::int32_t>(length));
}

Error livox_short_packet() {
    return make_error(ErrorCode::kFrameTooLarge, "Livox 包长度小于固定头部");
}

Error livox_packet_exceeds_buffer() {
    return make_error(ErrorCode::kFrameTooLarge, "Livox 包长度超过回调缓冲");
}

Error livox_truncated_points() {
    return make_error(ErrorCode::kFrameTooLarge, "Livox 点云包被截断");
}

Error livox_output_too_small(std::uint16_t dot_num) {
    return make_error(ErrorCode::kQueueFull, "Livox 点云输出缓冲不足",
                      static_cast<std::int32_t>(dot_num));
}

Error livox_unsupported_data_type(std::uint8_t data_type) {
    return make_error(ErrorCode::kUnsupportedFormat, "不支持的 Livox 点数据类型",
                      static_cast<std::int32_t>(data_type));
}

Error livox_payload_point_mismatch() {
    return make_error(ErrorCode::kInvalidArgument, "Livox 点云载荷长度与点数不匹配");
}

Error livox_invalid_imu_length() {
    return make_error(ErrorCode::kInvalidArgument, "Livox IMU 包长度非法");
}

} // namespace diesel::platform::adapted
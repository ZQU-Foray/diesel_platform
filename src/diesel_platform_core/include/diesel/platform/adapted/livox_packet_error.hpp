#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::adapted {

/**
 * @brief Livox 通信协议里厂商相关的字段取值。
 *
 * 只收录翻译错误所需的「包数据类型的线上常量」：点类型 → 每点字节数、以及 IMU
 * 包的字节数。**字节布局、字段偏移与坐标解析留在驱动的包解析器里**，本头文件
 * 只用来判断一个包是否合法、以及不合法的原因归到哪个平台错误码。
 *
 * 数值来源 Livox 通信协议（`LivoxLidarPointDataType`）。
 */
namespace livox_packet {

/// @brief IMU 包的数据类型。
inline constexpr std::uint8_t kDataTypeImu = 0x00;
/// @brief 高精度笛卡尔点（mm）。
inline constexpr std::uint8_t kDataTypeCartesianHigh = 0x01;
/// @brief 低精度笛卡尔点（cm）。
inline constexpr std::uint8_t kDataTypeCartesianLow = 0x02;
/// @brief 球坐标点（mm）。
inline constexpr std::uint8_t kDataTypeSpherical = 0x03;
/// @brief 双回波点。
inline constexpr std::uint8_t kDataTypeDualEcho = 0x11;

/// @brief 各点类型的线上字节数（packed）。
inline constexpr std::size_t kHighPointBytes = 14;
inline constexpr std::size_t kLowPointBytes = 8;
inline constexpr std::size_t kSphericalPointBytes = 10;
/// @brief IMU 载荷的线上字节数。
inline constexpr std::size_t kImuBytes = 24;

/**
 * @brief 点数据类型对应的每点字节数。
 *
 * @param data_type 协议里的数据类型字段。
 * @return 固定步长（字节）；不支持的类型返回 0。
 */
std::size_t point_size(std::uint8_t data_type) noexcept;

} // namespace livox_packet

/**
 * @brief 厂商包数据类型的分类结果。
 */
enum class LivoxPacketKind {
    /// @brief 点云包。
    kPointCloud,
    /// @brief IMU 包。
    kImu,
    /// @brief 驱动不支持的数据类型。
    kUnsupported,
};

/**
 * @brief 把包数据类型归类为点云 / IMU / 不支持。
 *
 * @param data_type 协议里的数据类型字段。
 * @return 分类结果。
 */
LivoxPacketKind livox_packet_kind(std::uint8_t data_type) noexcept;

/**
 * @brief 协议头部长度字段非法（小于固定头部长）。
 *
 * @param length 协议头部里的 `length` 字段。
 * @return `kInvalidArgument`，`vendor_code` 保存原始 `length`。
 */
Error livox_invalid_header_length(std::uint16_t length);

/**
 * @brief 包长度小于固定头部。
 *
 * @return `kFrameTooLarge` 错误。
 */
Error livox_short_packet();

/**
 * @brief 协议头部声明的长度超过回调缓冲。
 *
 * @return `kFrameTooLarge` 错误。
 */
Error livox_packet_exceeds_buffer();

/**
 * @brief 点云包在回调缓冲里被截断。
 *
 * @return `kFrameTooLarge` 错误。
 */
Error livox_truncated_points();

/**
 * @brief 输出缓冲放不下包里的点数。
 *
 * @param dot_num 包内点数。
 * @return `kQueueFull`，`vendor_code` 保存原始 `dot_num`。
 */
Error livox_output_too_small(std::uint16_t dot_num);

/**
 * @brief 不支持的点数据类型。
 *
 * @param data_type 协议里的数据类型字段。
 * @return `kUnsupportedFormat`，`vendor_code` 保存原始 `data_type`。
 */
Error livox_unsupported_data_type(std::uint8_t data_type);

/**
 * @brief 点云载荷长度与声明点数不匹配。
 *
 * @return `kInvalidArgument` 错误。
 */
Error livox_payload_point_mismatch();

/**
 * @brief IMU 包长度非法（越界或不足一个 IMU 载荷）。
 *
 * @return `kInvalidArgument` 错误。
 */
Error livox_invalid_imu_length();

} // namespace diesel::platform::adapted
#pragma once

#include <cstdint>
#include <string_view>

#include "diesel/platform/adapted/config.hpp"
#include "diesel/platform/result/result.hpp"
#include "mvs_api.hpp"
#include "timestamp.hpp"

namespace diesel::platform::driver::hikvision::detail {

/**
 * @brief 用到的 MVS 节点名。
 *
 * 全部是 GenICam 名字字符串，来源 `MvCameraControl.h` 的 `MV_CC_Set*Value` 系列
 * 接口说明与 `CameraParams.h` 的枚举定义；集中在此便于和文档 §6 的映射表对照。
 */
namespace node {

inline constexpr std::string_view kWidth = "Width";
inline constexpr std::string_view kHeight = "Height";
inline constexpr std::string_view kOffsetX = "OffsetX";
inline constexpr std::string_view kOffsetY = "OffsetY";
inline constexpr std::string_view kBinningHorizontal = "BinningHorizontal";
inline constexpr std::string_view kBinningVertical = "BinningVertical";
inline constexpr std::string_view kDecimationHorizontal = "DecimationHorizontal";
inline constexpr std::string_view kDecimationVertical = "DecimationVertical";
inline constexpr std::string_view kPixelFormat = "PixelFormat";
inline constexpr std::string_view kFrameRateEnable = "AcquisitionFrameRateEnable";
inline constexpr std::string_view kFrameRate = "AcquisitionFrameRate";
inline constexpr std::string_view kExposureAuto = "ExposureAuto";
inline constexpr std::string_view kExposureTime = "ExposureTime";
inline constexpr std::string_view kExposureLowerLimit = "AutoExposureTimeLowerLimit";
inline constexpr std::string_view kExposureUpperLimit = "AutoExposureTimeUpperLimit";
inline constexpr std::string_view kGainAuto = "GainAuto";
inline constexpr std::string_view kGain = "Gain";
inline constexpr std::string_view kGainLowerLimit = "AutoGainLowerLimit";
inline constexpr std::string_view kGainUpperLimit = "AutoGainUpperLimit";
inline constexpr std::string_view kTriggerMode = "TriggerMode";
inline constexpr std::string_view kTriggerSource = "TriggerSource";
inline constexpr std::string_view kTriggerActivation = "TriggerActivation";
inline constexpr std::string_view kLineDebouncerTime = "LineDebouncerTime";
inline constexpr std::string_view kPtpEnable = "GevIEEE1588";
inline constexpr std::string_view kPtpStatus = "GevIEEE1588Status";
inline constexpr std::string_view kPacketSize = "GevSCPSPacketSize";
inline constexpr std::string_view kPacketDelay = "GevSCPD";
inline constexpr std::string_view kHeartbeatTimeout = "GevHeartbeatTimeout";
inline constexpr std::string_view kDeviceTicksFrequency = "DeviceTicksFrequency";
inline constexpr std::string_view kGevTimestampTickFrequency = "GevTimestampTickFrequency";
inline constexpr std::string_view kTimestampTickFrequency = "TimestampTickFrequency";

} // namespace node

/**
 * @brief 应用一整套静态配置（`open()` 之后、`start_grabbing()` 之前）。
 *
 * 失败语义分两级：
 * - 几何、像素格式、曝光、增益、帧率、触发这些影响语义的写失败 → 直接返回错误，
 *   `open()` 整体失败（否则上层会拿到与配置不符的帧）；
 * - GigE 调优（包长、包间隔、心跳）与 PTP 使能属于尽力而为：失败只累加到
 *   `optional_errors`，不阻断 open。现场网卡差异大，这类写失败不该让相机不可用。
 *
 * @param optional_errors 输出参数，累加可选写失败的次数。
 */
Result<void> apply_config(MvsApi& api, void* handle, const adapted::CameraConfig& config,
                          std::uint32_t& optional_errors);

/**
 * @brief 应用运行时调参。
 *
 * `CameraTuning` 的字段是 `optional<optional<T>>`：外层空 = 不动，内层空 = 清除
 * （例如把 `exposure_us` 清空表示交回自动曝光）。任一字段失败立即返回，调用方
 * 负责记录「部分生效」。
 */
Result<void> apply_tuning(MvsApi& api, void* handle, const adapted::CameraTuning& tuning);

/**
 * @brief Adapted 像素格式 → MVS `PixelFormat` 枚举名；空表示该格式不在驱动映射域内。
 *
 * 映射域必须恰好等于 `adapted::is_supported_pixel_format()` 为 true 的集合——前者是
 * 「能写进设备」，后者是「取流链路能解释」。两侧不一致时 `open()` 会写出帧池
 * 解释不了的格式，或者把本来支持的格式误判为 `kUnsupportedFormat`；
 * `config_mapping_test` 的 `PixelFormatMapMatchesSupportedSet` 遍历
 * `types.hpp` 的枚举表把这条不变式钉住。
 */
std::string_view to_mvs_pixel_format(adapted::PixelFormat format) noexcept;

/// @brief `GevIEEE1588Status == "Slave"`；节点不存在或读取失败都返回 false。
bool query_ptp_slave(MvsApi& api, void* handle) noexcept;

/// @brief 本次频率探测的诊断；节点不支持不计错，非法数值单独计数。
struct TickFrequencyDiagnostics {
    std::uint32_t read_errors = 0;
    std::uint32_t invalid_values = 0;
    std::int32_t last_vendor_code = 0;
};

/**
 * @brief 按GigE、通用、旧节点顺序读取正数且不超uint32范围的tick频率。
 * 全部不可用时返回0，允许时间换算降级；diagnostics非空时覆盖为本次查询结果。
 * 后备节点成功不会抹掉此前的读取错误，便于现场诊断。
 */
std::uint32_t query_tick_frequency(MvsApi& api, void* handle,
                                   TickFrequencyDiagnostics* diagnostics = nullptr) noexcept;

/**
 * @brief 由相机配置与设备实况合成时间戳配置。
 *
 * 纯函数，便于单测：`ptp_slave` 与 `tick_frequency_hz` 由调用方探测后传入。
 */
TimestampConfig make_timestamp_config(const adapted::CameraConfig& config, bool ptp_slave,
                                      std::uint32_t tick_frequency_hz) noexcept;

} // namespace diesel::platform::driver::hikvision::detail

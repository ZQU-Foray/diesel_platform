#include "mvs_nodes.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <string_view>

#include "diesel/platform/adapted/config.hpp"
#include "diesel/platform/result/error.hpp"
#include "diesel/platform/adapted/mvs_error.hpp"

namespace diesel::platform::driver::hikvision::detail {

// 厂商码到平台错误码的翻译在 Adapted 层（include/diesel/platform/adapted/mvs_error.hpp），
// 这里只做名字引入，驱动侧调用点（mvs_error::kXxx / mvs_failure(...)）保持不变。
using adapted::make_mvs_error;
using adapted::map_mvs_error;
using adapted::mvs_failure;

// 命名空间不能 using 引入，用别名保持 mvs_error::kXxx 写法不变。
namespace mvs_error = adapted::mvs_error;

namespace {

/// @brief 只在非 0 时下发：`0` 在 `CameraConfig` 里表示「保留设备当前值」。
Result<void> set_int_if_set(MvsApi& api, void* handle, std::string_view node_name,
                            std::int64_t value) {
    if (value == 0) {
        return Result<void>();
    }
    return api.set_int(handle, node_name, value);
}

Result<void> set_optional_float(MvsApi& api, void* handle, std::string_view node_name,
                                const std::optional<double>& value) {
    if (!value.has_value()) {
        return Result<void>();
    }
    return api.set_float(handle, node_name, *value);
}

/**
 * @brief 写 `LineDebouncerTime`；该节点在 MVS/GenICam 是 **Integer**，单位 µs。
 *
 * Adapted 侧 `TriggerConfig::debounce_us` / `CameraTuning::trigger_debounce_us` 已经是微秒，
 * 与节点单位一致，因此只做取整、不做比例换算。整数节点没有小数位，
 * 用 `llround`（就近取整，远离零）而不是截断，避免 0.6 µs 被静默写成 0。
 */
Result<void> set_debounce_us(MvsApi& api, void* handle, double value_us) {
    if (!std::isfinite(value_us) || value_us < 0.0) {
        return Result<void>(
            make_error(ErrorCode::kInvalidArgument,
                       "camera.trigger.debounce_us 必须是非负有限值（µs），当前不可转换为整数"));
    }
    // LineDebouncerTime 的取值上限远小于 int64；这里只防御把无穷/超大值转成 UB。
    if (value_us > static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
        return Result<void>(make_error(ErrorCode::kInvalidArgument,
                                       "camera.trigger.debounce_us 超出整数范围（µs）"));
    }
    return api.set_int(handle, node::kLineDebouncerTime, std::llround(value_us));
}

std::string_view to_mvs_auto_mode(adapted::AutoMode mode) noexcept {
    switch (mode) {
    case adapted::AutoMode::kOff:
        return "Off";
    case adapted::AutoMode::kOnce:
        return "Once";
    case adapted::AutoMode::kContinuous:
        return "Continuous";
    }
    return "Off";
}

/// @brief 触发源：`kSoftware` → `Software`，`kLineN` → `LineN`。
std::string_view to_mvs_trigger_source(adapted::TriggerMode mode) noexcept {
    switch (mode) {
    case adapted::TriggerMode::kSoftware:
        return "Software";
    case adapted::TriggerMode::kLine0:
        return "Line0";
    case adapted::TriggerMode::kLine1:
        return "Line1";
    case adapted::TriggerMode::kLine2:
        return "Line2";
    case adapted::TriggerMode::kLine3:
        return "Line3";
    case adapted::TriggerMode::kOff:
        break;
    }
    return {};
}

std::string_view to_mvs_trigger_activation(adapted::TriggerActivation activation) noexcept {
    switch (activation) {
    case adapted::TriggerActivation::kRisingEdge:
        return "RisingEdge";
    case adapted::TriggerActivation::kFallingEdge:
        return "FallingEdge";
    case adapted::TriggerActivation::kLevelHigh:
        return "LevelHigh";
    case adapted::TriggerActivation::kLevelLow:
        return "LevelLow";
    }
    return "RisingEdge";
}

Result<void> apply_geometry(MvsApi& api, void* handle, const adapted::CameraConfig& config) {
    // 0 表示「保留设备当前分辨率」：裸写 0 会被 MVS 判成 MV_E_GC_RANGE。
    if (auto status = set_int_if_set(api, handle, node::kWidth, config.width); !status.ok()) {
        return status;
    }
    if (auto status = set_int_if_set(api, handle, node::kHeight, config.height); !status.ok()) {
        return status;
    }
    if (auto status = set_int_if_set(api, handle, node::kOffsetX, config.offset_x); !status.ok()) {
        return status;
    }
    if (auto status = set_int_if_set(api, handle, node::kOffsetY, config.offset_y); !status.ok()) {
        return status;
    }
    if (auto status =
            set_int_if_set(api, handle, node::kBinningHorizontal, config.binning_horizontal);
        !status.ok()) {
        return status;
    }
    if (auto status = set_int_if_set(api, handle, node::kBinningVertical, config.binning_vertical);
        !status.ok()) {
        return status;
    }
    if (auto status =
            set_int_if_set(api, handle, node::kDecimationHorizontal, config.decimation_horizontal);
        !status.ok()) {
        return status;
    }
    if (auto status =
            set_int_if_set(api, handle, node::kDecimationVertical, config.decimation_vertical);
        !status.ok()) {
        return status;
    }

    const std::string_view pixel_format = to_mvs_pixel_format(config.pixel_format);
    if (pixel_format.empty()) {
        // 可达：core 的 binder 只保证取值落在 `PixelFormat` 枚举内，设备能力由驱动
        // 判定。`is_supported_pixel_format()` 为 true ⇔ `to_mvs_pixel_format()` 非空，
        // 由 config_mapping_test 的 `PixelFormatMapMatchesSupportedSet` 钉住。
        return Result<void>(
            make_error(ErrorCode::kUnsupportedFormat,
                       std::string("Hikvision 驱动只支持 8 位 Mono/Bayer，当前配置为 ") +
                           std::string(adapted::to_string(config.pixel_format))));
    }
    return api.set_enum_by_string(handle, node::kPixelFormat, pixel_format);
}

Result<void> apply_frame_rate(MvsApi& api, void* handle, const adapted::CameraConfig& config) {
    const auto enable = api.set_bool(handle, node::kFrameRateEnable, config.frame_rate_enable);
    if (!enable.ok()) {
        return enable;
    }
    if (!config.frame_rate_hz.has_value()) {
        return Result<void>();
    }
    return api.set_float(handle, node::kFrameRate, *config.frame_rate_hz);
}

Result<void> apply_exposure(MvsApi& api, void* handle, const adapted::CameraConfig& config) {
    if (auto status = api.set_enum_by_string(handle, node::kExposureAuto,
                                             to_mvs_auto_mode(config.exposure_auto));
        !status.ok()) {
        return status;
    }
    if (config.exposure_auto != adapted::AutoMode::kOff) {
        // 自动曝光模式下 `camera.exposure_us` 由设备接管：不下发 `ExposureTime`
        // （写了也会被自动算法立刻覆盖，只会让「配置的含义」变得不可解释）。
        // 切回手动时以 `config.exposure_us` 为准，见 `apply_tuning()`。
        // 口径见 `decision.md`「2026-12-05 相机配置契约统一（B4）」。
        if (auto status = set_optional_float(api, handle, node::kExposureLowerLimit,
                                             config.exposure_auto_lower_us);
            !status.ok()) {
            return status;
        }
        return set_optional_float(api, handle, node::kExposureUpperLimit,
                                  config.exposure_auto_upper_us);
    }
    return set_optional_float(api, handle, node::kExposureTime, config.exposure_us);
}

Result<void> apply_gain(MvsApi& api, void* handle, const adapted::CameraConfig& config) {
    if (auto status =
            api.set_enum_by_string(handle, node::kGainAuto, to_mvs_auto_mode(config.gain_auto));
        !status.ok()) {
        return status;
    }
    if (auto status = set_optional_float(api, handle, node::kGain, config.gain_db); !status.ok()) {
        return status;
    }
    if (auto status =
            set_optional_float(api, handle, node::kGainLowerLimit, config.gain_auto_lower_db);
        !status.ok()) {
        return status;
    }
    return set_optional_float(api, handle, node::kGainUpperLimit, config.gain_auto_upper_db);
}

Result<void> apply_trigger(MvsApi& api, void* handle, const adapted::CameraConfig& config) {
    const adapted::TriggerMode mode = config.trigger.source.value_or(config.trigger.mode);
    if (config.trigger.mode == adapted::TriggerMode::kOff) {
        return api.set_enum_by_string(handle, node::kTriggerMode, "Off");
    }

    if (auto status = api.set_enum_by_string(handle, node::kTriggerMode, "On"); !status.ok()) {
        return status;
    }

    const std::string_view source = to_mvs_trigger_source(mode);
    if (source.empty()) {
        return Result<void>(make_error(ErrorCode::kInvalidArgument,
                                       "camera.trigger.mode 无法映射到 MVS TriggerSource"));
    }
    if (auto status = api.set_enum_by_string(handle, node::kTriggerSource, source); !status.ok()) {
        return status;
    }

    // 软触发没有物理线路，TriggerActivation / LineDebouncerTime 对设备无意义。
    if (mode == adapted::TriggerMode::kSoftware) {
        return Result<void>();
    }

    if (auto status = api.set_enum_by_string(handle, node::kTriggerActivation,
                                             to_mvs_trigger_activation(config.trigger.activation));
        !status.ok()) {
        return status;
    }
    if (!config.trigger.debounce_us.has_value()) {
        return Result<void>();
    }
    if (auto status = set_debounce_us(api, handle, *config.trigger.debounce_us); !status.ok()) {
        return status;
    }
    return Result<void>();
}

/**
 * @brief `attempt` 把一次可选节点写入的结果计入诊断。
 *
 * 可选节点失败不阻断 open（USB3 相机确实没有 `GeV*` 节点），但**不能静默**：
 * `sdk_errors` 只给出计数，没有节点名就无法定位是哪一个节点、被哪种错误拒绝。
 * 因此这里额外把「节点名 + vendor code」写到 stderr，供现场/回归日志取证。
 * 注意：不得改为返回值——`config_mapping_test.cpp` 的
 * `OptionalNodeFailuresAreCountedNotFatal` 固化了「只计数不失败」的契约。
 */
void report_optional_failure(std::string_view node_name, const Error& error) {
    std::fprintf(stderr, "[hikvision] 可选节点 %.*s 写入失败: code=%d vendor=%d message=%s\n",
                 static_cast<int>(node_name.size()), node_name.data(), static_cast<int>(error.code),
                 error.vendor_code, error.message.c_str());
}

/// @brief GigE 调优与 PTP：现场网卡差异大，写失败只计数，不阻断 open。
void apply_optional_nodes(MvsApi& api, void* handle, const adapted::CameraConfig& config,
                          std::uint32_t& optional_errors) {
    const auto attempt = [&optional_errors](std::string_view node_name, Result<void> status) {
        if (!status.ok()) {
            ++optional_errors;
            report_optional_failure(node_name, status.error());
        }
    };

    // packet_size = 0 表示不改；否则用配置值，配置值由上层用 MV_CC_GetOptimalPacketSize 得来。
    if (config.packet_size != 0) {
        attempt(node::kPacketSize, api.set_int(handle, node::kPacketSize, config.packet_size));
    }
    if (config.inter_packet_delay_us.has_value()) {
        attempt(node::kPacketDelay,
                api.set_int(handle, node::kPacketDelay,
                            static_cast<std::int64_t>(*config.inter_packet_delay_us)));
    }
    if (config.heartbeat_timeout_ms.has_value()) {
        attempt(node::kHeartbeatTimeout,
                api.set_int(handle, node::kHeartbeatTimeout,
                            static_cast<std::int64_t>(*config.heartbeat_timeout_ms)));
    }
    if (config.enable_ptp) {
        // GevIEEE1588 是 GenICam 枚举（Off/On），不是 Boolean；写错类型会被 MVS 以
        // 节点类型不符拒绝，随后 GevIEEE1588Status 永远不会是 Slave，kPtp 时间戳失效。
        // 见 decision.md「HIK PTP / 去抖节点类型口径」。`enable_ptp=false` 时不写：
        // 该字段默认 false，硬写 "Off" 只会给每台相机多一次无收益的写。
        attempt(node::kPtpEnable, api.set_enum_by_string(handle, node::kPtpEnable, "On"));
    }
}

} // namespace

Result<void> apply_config(MvsApi& api, void* handle, const adapted::CameraConfig& config,
                          std::uint32_t& optional_errors) {
    if (auto status = apply_geometry(api, handle, config); !status.ok()) {
        return status;
    }
    if (auto status = apply_frame_rate(api, handle, config); !status.ok()) {
        return status;
    }
    if (auto status = apply_exposure(api, handle, config); !status.ok()) {
        return status;
    }
    if (auto status = apply_gain(api, handle, config); !status.ok()) {
        return status;
    }
    if (auto status = apply_trigger(api, handle, config); !status.ok()) {
        return status;
    }

    apply_optional_nodes(api, handle, config, optional_errors);
    return Result<void>();
}

Result<void> apply_tuning(MvsApi& api, void* handle, const adapted::CameraTuning& tuning) {
    if (tuning.frame_rate_hz.has_value()) {
        const auto& frame_rate = *tuning.frame_rate_hz;
        if (frame_rate.has_value()) {
            if (auto status = api.set_bool(handle, node::kFrameRateEnable, true); !status.ok()) {
                return status;
            }
            if (auto status = api.set_float(handle, node::kFrameRate, *frame_rate); !status.ok()) {
                return status;
            }
        } else {
            // 内层空 = 清除限速：等价于关掉帧率使能，让设备跑自由运行。
            if (auto status = api.set_bool(handle, node::kFrameRateEnable, false); !status.ok()) {
                return status;
            }
        }
    }

    if (tuning.exposure_auto.has_value()) {
        if (auto status = api.set_enum_by_string(handle, node::kExposureAuto,
                                                 to_mvs_auto_mode(*tuning.exposure_auto));
            !status.ok()) {
            return status;
        }
    }
    if (tuning.exposure_us.has_value()) {
        const auto& exposure = *tuning.exposure_us;
        if (exposure.has_value()) {
            if (auto status = api.set_float(handle, node::kExposureTime, *exposure); !status.ok()) {
                return status;
            }
        } else {
            // 内层空 = 交回自动曝光。
            if (auto status = api.set_enum_by_string(handle, node::kExposureAuto, "Continuous");
                !status.ok()) {
                return status;
            }
        }
    }
    if (auto status = set_optional_float(api, handle, node::kExposureLowerLimit,
                                         tuning.exposure_auto_lower_us.value_or(std::nullopt));
        !status.ok()) {
        return status;
    }
    if (auto status = set_optional_float(api, handle, node::kExposureUpperLimit,
                                         tuning.exposure_auto_upper_us.value_or(std::nullopt));
        !status.ok()) {
        return status;
    }

    if (tuning.gain_auto.has_value()) {
        if (auto status = api.set_enum_by_string(handle, node::kGainAuto,
                                                 to_mvs_auto_mode(*tuning.gain_auto));
            !status.ok()) {
            return status;
        }
    }
    if (tuning.gain_db.has_value()) {
        const auto& gain = *tuning.gain_db;
        if (gain.has_value()) {
            if (auto status = api.set_float(handle, node::kGain, *gain); !status.ok()) {
                return status;
            }
        } else {
            if (auto status = api.set_enum_by_string(handle, node::kGainAuto, "Continuous");
                !status.ok()) {
                return status;
            }
        }
    }
    if (auto status = set_optional_float(api, handle, node::kGainLowerLimit,
                                         tuning.gain_auto_lower_db.value_or(std::nullopt));
        !status.ok()) {
        return status;
    }
    if (auto status = set_optional_float(api, handle, node::kGainUpperLimit,
                                         tuning.gain_auto_upper_db.value_or(std::nullopt));
        !status.ok()) {
        return status;
    }

    if (tuning.trigger_debounce_us.has_value()) {
        const auto& debounce = *tuning.trigger_debounce_us;
        // 内层空 = 明确写 0（不是跳过）：运行期把去抖清回设备默认的零时延。
        if (auto status = set_debounce_us(api, handle, debounce.value_or(0.0)); !status.ok()) {
            return status;
        }
    }

    // 时间戳相关字段只影响驱动侧换算，不写设备；由 CameraImpl 更新自身配置。
    return Result<void>();
}

bool query_ptp_slave(MvsApi& api, void* handle) noexcept {
    auto status = api.get_enum(handle, node::kPtpStatus);
    return status.ok() && status.value() == "Slave";
}

std::uint32_t query_tick_frequency(MvsApi& api, void* handle,
                                   TickFrequencyDiagnostics* diagnostics) noexcept {
    TickFrequencyDiagnostics local;
    auto& report = diagnostics ? *diagnostics : local;
    report = {};
    for (const auto name : {node::kGevTimestampTickFrequency, node::kTimestampTickFrequency,
                            node::kDeviceTicksFrequency}) {
        const auto status = api.get_int(handle, name);
        if (!status.ok()) {
            if (status.error().vendor_code != static_cast<std::int32_t>(mvs_error::kSupport)) {
                ++report.read_errors;
                report.last_vendor_code = status.error().vendor_code;
            }
            continue;
        }
        if (status.value() <= 0 || status.value() > std::numeric_limits<std::uint32_t>::max()) {
            ++report.invalid_values;
            continue;
        }
        return static_cast<std::uint32_t>(status.value());
    }
    return 0;
}

TimestampConfig make_timestamp_config(const adapted::CameraConfig& config, bool ptp_slave,
                                      std::uint32_t tick_frequency_hz) noexcept {
    TimestampConfig result;
    result.source = config.timestamp_source;
    result.device_to_host_offset_ns = config.device_to_host_offset_ns.value_or(0);
    // 曝光延迟用 double 配置，换算到纳秒后按整型参与计算。
    result.exposure_to_host_latency_ns =
        static_cast<std::int64_t>(config.exposure_to_host_latency_ns.value_or(0.0));
    result.allow_unsynced_stamp = config.allow_unsynced_stamp;
    // PTP 只在显式开启时采纳，避免设备单方面进入 Slave 就打上 kPtp 标记。
    result.ptp_slave = config.enable_ptp && ptp_slave;
    result.tick_frequency_hz = tick_frequency_hz;
    return result;
}

/// @brief Adapted 像素格式 → MVS `PixelFormat` 枚举名；空表示该格式不在驱动映射域内。
std::string_view to_mvs_pixel_format(adapted::PixelFormat format) noexcept {
    switch (format) {
    case adapted::PixelFormat::kMono8:
        return "Mono8";
    case adapted::PixelFormat::kBayerRG8:
        return "BayerRG8";
    case adapted::PixelFormat::kBayerGR8:
        return "BayerGR8";
    case adapted::PixelFormat::kBayerGB8:
        return "BayerGB8";
    case adapted::PixelFormat::kBayerBG8:
        return "BayerBG8";
    default:
        return {};
    }
}

} // namespace diesel::platform::driver::hikvision::detail

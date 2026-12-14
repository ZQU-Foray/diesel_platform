#include "diesel/platform/adapted/config_binder.hpp"

#include <cstdint>
#include <initializer_list>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "diesel/platform/adapted/types.hpp"

namespace diesel::platform::adapted {

namespace {

param::ParamSpec make_spec(std::string name, param::ParamType type,
                           param::ParamValue default_value) {
    param::ParamSpec spec;
    spec.name = std::move(name);
    spec.type = type;
    spec.default_value = std::move(default_value);
    return spec;
}

void allow(param::ParamSpec& spec, std::initializer_list<const char*> values) {
    for (const char* value : values) {
        spec.allowed_values.emplace_back(value);
    }
}

void add(param::ParamSchema& schema, param::ParamSpec spec) {
    param::ParamResult result = schema.add(std::move(spec));
    if (!result.ok()) {
        throw std::logic_error("invalid built-in adapted schema: " + result.to_string());
    }
}

template <typename T> Result<T> invalid(std::string message) {
    return Result<T>::failure(Error{ErrorCode::kInvalidArgument, std::move(message), 0});
}

std::optional<Transport> parse_transport(std::string_view text) {
    if (text == "any") {
        return Transport::kAny;
    }
    if (text == "gige") {
        return Transport::kGigE;
    }
    if (text == "usb3") {
        return Transport::kUsb3;
    }
    return std::nullopt;
}

/**
 * @brief 像素格式文本 → 枚举。
 *
 * 遍历 `adapted::pixel_format_at()`（`types.hpp` 的枚举表）按 `adapted::to_string()` 反查，
 * 因此配置键接受的取值集合恒等于 `PixelFormat` 枚举集合，不会与枚举漂移。
 */
std::optional<PixelFormat> parse_pixel_format(std::string_view text) {
    for (std::size_t index = 0; index < kPixelFormatCount; ++index) {
        const PixelFormat format = pixel_format_at(index);
        if (text == to_string(format)) {
            return format;
        }
    }
    return std::nullopt;
}

std::optional<TriggerMode> parse_trigger_mode(std::string_view text) {
    if (text == "off") {
        return TriggerMode::kOff;
    }
    if (text == "software") {
        return TriggerMode::kSoftware;
    }
    if (text == "line0") {
        return TriggerMode::kLine0;
    }
    if (text == "line1") {
        return TriggerMode::kLine1;
    }
    if (text == "line2") {
        return TriggerMode::kLine2;
    }
    if (text == "line3") {
        return TriggerMode::kLine3;
    }
    return std::nullopt;
}

std::optional<TriggerActivation> parse_trigger_activation(std::string_view text) {
    if (text == "rising_edge") {
        return TriggerActivation::kRisingEdge;
    }
    if (text == "falling_edge") {
        return TriggerActivation::kFallingEdge;
    }
    if (text == "level_high") {
        return TriggerActivation::kLevelHigh;
    }
    if (text == "level_low") {
        return TriggerActivation::kLevelLow;
    }
    return std::nullopt;
}

std::optional<AutoMode> parse_auto_mode(std::string_view text) {
    if (text == "off") {
        return AutoMode::kOff;
    }
    if (text == "once") {
        return AutoMode::kOnce;
    }
    if (text == "continuous") {
        return AutoMode::kContinuous;
    }
    return std::nullopt;
}

std::optional<TimestampSource> parse_timestamp_source(std::string_view text) {
    if (text == "auto") {
        return TimestampSource::kAuto;
    }
    if (text == "device") {
        return TimestampSource::kDevice;
    }
    if (text == "host_receive") {
        return TimestampSource::kHostReceive;
    }
    return std::nullopt;
}

std::optional<LidarConfig::PointDataType> parse_data_type(std::string_view text) {
    if (text == "high") {
        return LidarConfig::PointDataType::kHigh;
    }
    if (text == "low") {
        return LidarConfig::PointDataType::kLow;
    }
    if (text == "spherical") {
        return LidarConfig::PointDataType::kSpherical;
    }
    if (text == "dual_echo") {
        return LidarConfig::PointDataType::kDualEcho;
    }
    return std::nullopt;
}

std::optional<LidarConfig::ScanPattern> parse_scan_pattern(std::string_view text) {
    if (text == "non_repetitive") {
        return LidarConfig::ScanPattern::kNonRepetitive;
    }
    if (text == "repetitive") {
        return LidarConfig::ScanPattern::kRepetitive;
    }
    return std::nullopt;
}

} // namespace

param::ParamSchema make_camera_param_schema() {
    param::ParamSchema schema;

    param::ParamSpec serial =
        make_spec("camera.serial", param::ParamType::kString, param::ParamValue(""));
    serial.hot_reloadable = false;
    serial.description = "相机序列号（首选设备选择条件）";
    add(schema, std::move(serial));

    param::ParamSpec user_name =
        make_spec("camera.user_defined_name", param::ParamType::kString, param::ParamValue(""));
    user_name.hot_reloadable = false;
    add(schema, std::move(user_name));

    param::ParamSpec model =
        make_spec("camera.model", param::ParamType::kString, param::ParamValue(""));
    model.hot_reloadable = false;
    add(schema, std::move(model));

    param::ParamSpec ip =
        make_spec("camera.ip_address", param::ParamType::kString, param::ParamValue(""));
    ip.hot_reloadable = false;
    ip.description = "GigE 相机 IP";
    add(schema, std::move(ip));

    param::ParamSpec transport =
        make_spec("camera.transport", param::ParamType::kString, param::ParamValue("any"));
    transport.hot_reloadable = false;
    allow(transport, {"any", "gige", "usb3"});
    add(schema, std::move(transport));

    param::ParamSpec index =
        make_spec("camera.index", param::ParamType::kInt, param::ParamValue(0));
    index.minimum = param::ParamValue(0);
    index.maximum = param::ParamValue(255);
    index.hot_reloadable = false;
    add(schema, std::move(index));

    param::ParamSpec width =
        make_spec("camera.width", param::ParamType::kInt, param::ParamValue(0));
    width.minimum = param::ParamValue(0);
    width.maximum = param::ParamValue(65535);
    width.hot_reloadable = false;
    add(schema, std::move(width));

    param::ParamSpec height =
        make_spec("camera.height", param::ParamType::kInt, param::ParamValue(0));
    height.minimum = param::ParamValue(0);
    height.maximum = param::ParamValue(65535);
    height.hot_reloadable = false;
    add(schema, std::move(height));

    param::ParamSpec offset_x =
        make_spec("camera.offset_x", param::ParamType::kInt, param::ParamValue(0));
    offset_x.minimum = param::ParamValue(0);
    offset_x.maximum = param::ParamValue(65535);
    offset_x.hot_reloadable = false;
    add(schema, std::move(offset_x));

    param::ParamSpec offset_y =
        make_spec("camera.offset_y", param::ParamType::kInt, param::ParamValue(0));
    offset_y.minimum = param::ParamValue(0);
    offset_y.maximum = param::ParamValue(65535);
    offset_y.hot_reloadable = false;
    add(schema, std::move(offset_y));

    param::ParamSpec format = make_spec("camera.pixel_format", param::ParamType::kString,
                                        param::ParamValue(to_string(PixelFormat::kBayerRG8)));
    format.hot_reloadable = false;
    // 允许值来自 `types.hpp` 的枚举表：键空间与 `PixelFormat` 枚举恒等。
    // 哪些格式真的能写进设备由驱动在 open() 时判定（返回 kUnsupportedFormat）。
    for (std::size_t index = 0; index < kPixelFormatCount; ++index) {
        format.allowed_values.emplace_back(to_string(pixel_format_at(index)));
    }
    add(schema, std::move(format));

    param::ParamSpec frame_rate =
        make_spec("camera.frame_rate_hz", param::ParamType::kDouble, param::ParamValue(0.0));
    frame_rate.minimum = param::ParamValue(0.0);
    frame_rate.maximum = param::ParamValue(1000.0);
    frame_rate.description =
        "自由运行帧率（Hz）；0 表示未设置；与 camera.trigger_mode 非 off 互斥（配置期报错）";
    frame_rate.hot_reloadable = true;
    add(schema, std::move(frame_rate));

    param::ParamSpec exposure =
        make_spec("camera.exposure_us", param::ParamType::kDouble, param::ParamValue(-1.0));
    exposure.minimum = param::ParamValue(-1.0);
    exposure.maximum = param::ParamValue(10000000.0);
    exposure.description =
        "曝光时间（微秒）；-1 表示未设置；camera.exposure_auto 非 off 时不下发，切回 off 时生效";
    exposure.hot_reloadable = true;
    add(schema, std::move(exposure));

    param::ParamSpec gain =
        make_spec("camera.gain_db", param::ParamType::kDouble, param::ParamValue(-1.0));
    gain.minimum = param::ParamValue(-1.0);
    gain.maximum = param::ParamValue(48.0);
    gain.description = "增益（dB）；-1 表示未设置";
    gain.hot_reloadable = true;
    add(schema, std::move(gain));

    param::ParamSpec trigger_mode =
        make_spec("camera.trigger_mode", param::ParamType::kString, param::ParamValue("off"));
    trigger_mode.hot_reloadable = false;
    allow(trigger_mode, {"off", "software", "line0", "line1", "line2", "line3"});
    add(schema, std::move(trigger_mode));

    param::ParamSpec trigger_activation = make_spec(
        "camera.trigger_activation", param::ParamType::kString, param::ParamValue("rising_edge"));
    trigger_activation.hot_reloadable = false;
    allow(trigger_activation, {"rising_edge", "falling_edge", "level_high", "level_low"});
    add(schema, std::move(trigger_activation));

    param::ParamSpec buffer_count =
        make_spec("camera.buffer_count", param::ParamType::kInt, param::ParamValue(4));
    buffer_count.minimum = param::ParamValue(1);
    buffer_count.maximum = param::ParamValue(64);
    buffer_count.hot_reloadable = false;
    add(schema, std::move(buffer_count));

    param::ParamSpec sdk_node_count =
        make_spec("camera.sdk_node_count", param::ParamType::kInt, param::ParamValue(5));
    sdk_node_count.minimum = param::ParamValue(1);
    sdk_node_count.maximum = param::ParamValue(64);
    sdk_node_count.hot_reloadable = false;
    add(schema, std::move(sdk_node_count));

    param::ParamSpec ptp =
        make_spec("camera.enable_ptp", param::ParamType::kBool, param::ParamValue(false));
    ptp.hot_reloadable = false;
    add(schema, std::move(ptp));

    param::ParamSpec unsynced =
        make_spec("camera.allow_unsynced_stamp", param::ParamType::kBool, param::ParamValue(true));
    unsynced.hot_reloadable = true;
    add(schema, std::move(unsynced));

    param::ParamSpec binning_h =
        make_spec("camera.binning_horizontal", param::ParamType::kInt, param::ParamValue(0));
    binning_h.minimum = param::ParamValue(0);
    binning_h.maximum = param::ParamValue(64);
    binning_h.hot_reloadable = false;
    binning_h.description = "水平合并；0 表示不改设备值";
    add(schema, std::move(binning_h));

    param::ParamSpec binning_v =
        make_spec("camera.binning_vertical", param::ParamType::kInt, param::ParamValue(0));
    binning_v.minimum = param::ParamValue(0);
    binning_v.maximum = param::ParamValue(64);
    binning_v.hot_reloadable = false;
    add(schema, std::move(binning_v));

    param::ParamSpec decimation_h =
        make_spec("camera.decimation_horizontal", param::ParamType::kInt, param::ParamValue(0));
    decimation_h.minimum = param::ParamValue(0);
    decimation_h.maximum = param::ParamValue(64);
    decimation_h.hot_reloadable = false;
    decimation_h.description = "水平抽点；0 表示不改设备值";
    add(schema, std::move(decimation_h));

    param::ParamSpec decimation_v =
        make_spec("camera.decimation_vertical", param::ParamType::kInt, param::ParamValue(0));
    decimation_v.minimum = param::ParamValue(0);
    decimation_v.maximum = param::ParamValue(64);
    decimation_v.hot_reloadable = false;
    add(schema, std::move(decimation_v));

    param::ParamSpec frame_rate_enable =
        make_spec("camera.frame_rate_enable", param::ParamType::kBool, param::ParamValue(true));
    frame_rate_enable.description = "AcquisitionFrameRateEnable";
    frame_rate_enable.hot_reloadable = true;
    add(schema, std::move(frame_rate_enable));

    param::ParamSpec exposure_auto =
        make_spec("camera.exposure_auto", param::ParamType::kString, param::ParamValue("off"));
    allow(exposure_auto, {"off", "once", "continuous"});
    exposure_auto.description = "曝光自动模式；非 off 时设备接管曝光，camera.exposure_us 不下发";
    exposure_auto.hot_reloadable = true;
    add(schema, std::move(exposure_auto));

    param::ParamSpec exposure_lower = make_spec("camera.exposure_auto_lower_us",
                                                param::ParamType::kDouble, param::ParamValue(-1.0));
    exposure_lower.minimum = param::ParamValue(-1.0);
    exposure_lower.maximum = param::ParamValue(10000000.0);
    exposure_lower.description = "自动曝光下限（微秒）；-1 表示未设置";
    exposure_lower.hot_reloadable = true;
    add(schema, std::move(exposure_lower));

    param::ParamSpec exposure_upper = make_spec("camera.exposure_auto_upper_us",
                                                param::ParamType::kDouble, param::ParamValue(-1.0));
    exposure_upper.minimum = param::ParamValue(-1.0);
    exposure_upper.maximum = param::ParamValue(10000000.0);
    exposure_upper.description = "自动曝光上限（微秒）；-1 表示未设置";
    exposure_upper.hot_reloadable = true;
    add(schema, std::move(exposure_upper));

    param::ParamSpec gain_auto =
        make_spec("camera.gain_auto", param::ParamType::kString, param::ParamValue("off"));
    allow(gain_auto, {"off", "once", "continuous"});
    gain_auto.description = "增益自动模式；非 off 时 camera.gain_db 被忽略";
    gain_auto.hot_reloadable = true;
    add(schema, std::move(gain_auto));

    param::ParamSpec gain_lower =
        make_spec("camera.gain_auto_lower_db", param::ParamType::kDouble, param::ParamValue(-1.0));
    gain_lower.minimum = param::ParamValue(-1.0);
    gain_lower.maximum = param::ParamValue(48.0);
    gain_lower.description = "自动增益下限（dB）；-1 表示未设置";
    gain_lower.hot_reloadable = true;
    add(schema, std::move(gain_lower));

    param::ParamSpec gain_upper =
        make_spec("camera.gain_auto_upper_db", param::ParamType::kDouble, param::ParamValue(-1.0));
    gain_upper.minimum = param::ParamValue(-1.0);
    gain_upper.maximum = param::ParamValue(48.0);
    gain_upper.description = "自动增益上限（dB）；-1 表示未设置";
    gain_upper.hot_reloadable = true;
    add(schema, std::move(gain_upper));

    param::ParamSpec trigger_source =
        make_spec("camera.trigger_source", param::ParamType::kString, param::ParamValue(""));
    trigger_source.hot_reloadable = false;
    allow(trigger_source, {"", "software", "line0", "line1", "line2", "line3"});
    trigger_source.description = "显式触发源；空表示由 camera.trigger_mode 推导";
    add(schema, std::move(trigger_source));

    param::ParamSpec trigger_debounce =
        make_spec("camera.trigger_debounce_us", param::ParamType::kDouble, param::ParamValue(-1.0));
    trigger_debounce.minimum = param::ParamValue(-1.0);
    trigger_debounce.maximum = param::ParamValue(1000000.0);
    trigger_debounce.description = "触发线路去抖时间（微秒）；-1 表示未设置";
    trigger_debounce.hot_reloadable = true;
    add(schema, std::move(trigger_debounce));

    param::ParamSpec packet_size =
        make_spec("camera.packet_size", param::ParamType::kInt, param::ParamValue(0));
    packet_size.minimum = param::ParamValue(0);
    packet_size.maximum = param::ParamValue(65535);
    packet_size.hot_reloadable = false;
    packet_size.description = "GevSCPSPacketSize；0 表示不改设备值（巨帧常见 9000）";
    add(schema, std::move(packet_size));

    param::ParamSpec inter_packet =
        make_spec("camera.inter_packet_delay_us", param::ParamType::kInt, param::ParamValue(-1));
    inter_packet.minimum = param::ParamValue(-1);
    inter_packet.maximum = param::ParamValue(1000000);
    inter_packet.hot_reloadable = false;
    inter_packet.description = "GevSCPD 包间延迟（微秒）；-1 表示未设置";
    add(schema, std::move(inter_packet));

    param::ParamSpec heartbeat =
        make_spec("camera.heartbeat_timeout_ms", param::ParamType::kInt, param::ParamValue(-1));
    heartbeat.minimum = param::ParamValue(-1);
    heartbeat.maximum = param::ParamValue(600000);
    heartbeat.hot_reloadable = false;
    heartbeat.description = "GevHeartbeatTimeout（毫秒）；-1 表示未设置";
    add(schema, std::move(heartbeat));

    param::ParamSpec net_export =
        make_spec("camera.net_export", param::ParamType::kInt, param::ParamValue(-1));
    net_export.minimum = param::ParamValue(-1);
    net_export.maximum = param::ParamValue(255);
    net_export.hot_reloadable = false;
    net_export.description = "枚举结果中的 nNetExport（网卡索引）；-1 表示自动";
    add(schema, std::move(net_export));

    param::ParamSpec pool_limit =
        make_spec("camera.pool_memory_limit_bytes", param::ParamType::kInt, param::ParamValue(0));
    pool_limit.minimum = param::ParamValue(0);
    pool_limit.hot_reloadable = false;
    pool_limit.description = "帧池总内存上限（字节）；0 表示不限制";
    add(schema, std::move(pool_limit));

    param::ParamSpec timestamp_source =
        make_spec("camera.timestamp_source", param::ParamType::kString, param::ParamValue("auto"));
    allow(timestamp_source, {"auto", "device", "host_receive"});
    timestamp_source.description = "时间戳来源策略；auto 走 driver_hikvision.md §7 的优先级";
    timestamp_source.hot_reloadable = true;
    add(schema, std::move(timestamp_source));

    param::ParamSpec device_offset =
        make_spec("camera.device_to_host_offset_ns", param::ParamType::kInt, param::ParamValue(0));
    device_offset.description = "设备计数→主机时间的标定偏移（纳秒）；0 表示未标定";
    device_offset.hot_reloadable = true;
    add(schema, std::move(device_offset));

    param::ParamSpec exposure_latency = make_spec(
        "camera.exposure_to_host_latency_ns", param::ParamType::kDouble, param::ParamValue(-1.0));
    exposure_latency.minimum = param::ParamValue(-1.0);
    exposure_latency.maximum = param::ParamValue(1000000000.0);
    exposure_latency.description = "曝光→主机接收的标定延迟（纳秒）；-1 表示未标定";
    exposure_latency.hot_reloadable = true;
    add(schema, std::move(exposure_latency));

    param::ParamSpec frame_id =
        make_spec("camera.frame_id", param::ParamType::kString, param::ParamValue("camera"));
    frame_id.hot_reloadable = true;
    add(schema, std::move(frame_id));

    return schema;
}

param::ParamSchema make_lidar_param_schema() {
    param::ParamSchema schema;

    param::ParamSpec serial =
        make_spec("lidar.serial", param::ParamType::kString, param::ParamValue(""));
    serial.hot_reloadable = false;
    add(schema, std::move(serial));

    param::ParamSpec user_name =
        make_spec("lidar.user_defined_name", param::ParamType::kString, param::ParamValue(""));
    user_name.hot_reloadable = false;
    add(schema, std::move(user_name));

    param::ParamSpec model =
        make_spec("lidar.model", param::ParamType::kString, param::ParamValue(""));
    model.hot_reloadable = false;
    add(schema, std::move(model));

    param::ParamSpec ip =
        make_spec("lidar.ip_address", param::ParamType::kString, param::ParamValue(""));
    ip.hot_reloadable = false;
    ip.description = "雷达 IP";
    add(schema, std::move(ip));

    param::ParamSpec transport =
        make_spec("lidar.transport", param::ParamType::kString, param::ParamValue("any"));
    transport.hot_reloadable = false;
    allow(transport, {"any", "gige"});
    add(schema, std::move(transport));

    param::ParamSpec index = make_spec("lidar.index", param::ParamType::kInt, param::ParamValue(0));
    index.minimum = param::ParamValue(0);
    index.maximum = param::ParamValue(255);
    index.hot_reloadable = false;
    add(schema, std::move(index));

    param::ParamSpec host_ip =
        make_spec("lidar.host_ip", param::ParamType::kString, param::ParamValue(""));
    host_ip.hot_reloadable = false;
    host_ip.description = "主机网卡 IP";
    add(schema, std::move(host_ip));

    param::ParamSpec json_path =
        make_spec("lidar.config_json_path", param::ParamType::kString, param::ParamValue(""));
    json_path.hot_reloadable = false;
    add(schema, std::move(json_path));

    param::ParamSpec runtime_dir =
        make_spec("lidar.runtime_dir", param::ParamType::kString, param::ParamValue(""));
    runtime_dir.hot_reloadable = false;
    add(schema, std::move(runtime_dir));

    param::ParamSpec data_type =
        make_spec("lidar.data_type", param::ParamType::kString, param::ParamValue("high"));
    data_type.hot_reloadable = false;
    allow(data_type, {"high", "low", "spherical", "dual_echo"});
    add(schema, std::move(data_type));

    param::ParamSpec scan_pattern = make_spec("lidar.scan_pattern", param::ParamType::kString,
                                              param::ParamValue("non_repetitive"));
    scan_pattern.hot_reloadable = false;
    allow(scan_pattern, {"non_repetitive", "repetitive"});
    add(schema, std::move(scan_pattern));

    param::ParamSpec dual_emit =
        make_spec("lidar.dual_emit", param::ParamType::kBool, param::ParamValue(false));
    dual_emit.hot_reloadable = false;
    add(schema, std::move(dual_emit));

    param::ParamSpec imu_enabled =
        make_spec("lidar.imu_enabled", param::ParamType::kBool, param::ParamValue(true));
    imu_enabled.hot_reloadable = false;
    add(schema, std::move(imu_enabled));

    param::ParamSpec line_num =
        make_spec("lidar.line_num", param::ParamType::kInt, param::ParamValue(0));
    line_num.minimum = param::ParamValue(0);
    line_num.maximum = param::ParamValue(255);
    line_num.hot_reloadable = false;
    add(schema, std::move(line_num));

    param::ParamSpec ring_slots =
        make_spec("lidar.packet_ring_slots", param::ParamType::kInt, param::ParamValue(4096));
    ring_slots.minimum = param::ParamValue(1);
    ring_slots.maximum = param::ParamValue(65536);
    ring_slots.hot_reloadable = false;
    add(schema, std::move(ring_slots));

    param::ParamSpec max_packet =
        make_spec("lidar.max_packet_bytes", param::ParamType::kInt, param::ParamValue(1500));
    max_packet.minimum = param::ParamValue(36);
    max_packet.maximum = param::ParamValue(65535);
    max_packet.hot_reloadable = false;
    add(schema, std::move(max_packet));

    param::ParamSpec point_capacity =
        make_spec("lidar.point_buffer_capacity", param::ParamType::kInt, param::ParamValue(200000));
    point_capacity.minimum = param::ParamValue(1);
    point_capacity.maximum = param::ParamValue(2000000);
    point_capacity.hot_reloadable = false;
    add(schema, std::move(point_capacity));

    param::ParamSpec frame_count =
        make_spec("lidar.frame_buffer_count", param::ParamType::kInt, param::ParamValue(3));
    frame_count.minimum = param::ParamValue(1);
    frame_count.maximum = param::ParamValue(32);
    frame_count.hot_reloadable = false;
    add(schema, std::move(frame_count));

    param::ParamSpec frame_duration =
        make_spec("lidar.frame_duration_ms", param::ParamType::kInt, param::ParamValue(100));
    frame_duration.minimum = param::ParamValue(10);
    frame_duration.maximum = param::ParamValue(1000);
    frame_duration.hot_reloadable = false;
    add(schema, std::move(frame_duration));

    param::ParamSpec frame_timeout =
        make_spec("lidar.frame_timeout_ms", param::ParamType::kInt, param::ParamValue(200));
    frame_timeout.minimum = param::ParamValue(1);
    frame_timeout.maximum = param::ParamValue(10000);
    frame_timeout.hot_reloadable = false;
    add(schema, std::move(frame_timeout));

    param::ParamSpec frame_id =
        make_spec("lidar.frame_id", param::ParamType::kString, param::ParamValue("lidar"));
    frame_id.hot_reloadable = false;
    add(schema, std::move(frame_id));

    return schema;
}

Result<CameraConfig> bind_camera_config(const param::ParamSnapshot& snapshot) {
    CameraConfig config;

    config.selector.serial = snapshot.get_string("camera.serial", "");
    config.selector.user_defined_name = snapshot.get_string("camera.user_defined_name", "");
    config.selector.model = snapshot.get_string("camera.model", "");
    config.selector.ip_address = snapshot.get_string("camera.ip_address", "");
    config.selector.index = static_cast<std::uint32_t>(snapshot.get_int("camera.index", 0));

    const std::string transport_text = snapshot.get_string("camera.transport", "any");
    const std::optional<Transport> transport = parse_transport(transport_text);
    if (!transport.has_value()) {
        return invalid<CameraConfig>("camera.transport: unknown value '" + transport_text + "'");
    }
    config.selector.transport = *transport;

    const std::int64_t width = snapshot.get_int("camera.width", 0);
    const std::int64_t height = snapshot.get_int("camera.height", 0);
    const std::int64_t offset_x = snapshot.get_int("camera.offset_x", 0);
    const std::int64_t offset_y = snapshot.get_int("camera.offset_y", 0);
    config.width = static_cast<std::uint32_t>(width);
    config.height = static_cast<std::uint32_t>(height);
    config.offset_x = static_cast<std::uint32_t>(offset_x);
    config.offset_y = static_cast<std::uint32_t>(offset_y);

    const std::string format_text =
        snapshot.get_string("camera.pixel_format", to_string(PixelFormat::kBayerRG8));
    const std::optional<PixelFormat> format = parse_pixel_format(format_text);
    if (!format.has_value()) {
        return invalid<CameraConfig>("camera.pixel_format: unknown value '" + format_text + "'");
    }
    // 这里只校验「是否是可解析的枚举值」；设备能力是驱动的事——Hikvision 对
    // 8 位 Mono/Bayer 之外的格式在 apply_geometry() 返回 kUnsupportedFormat，
    // 该分支因此可达（B4-4）。core 不替驱动预筛，避免与驱动映射表漂移。
    config.pixel_format = *format;

    const double frame_rate = snapshot.get_double("camera.frame_rate_hz", 0.0);
    if (frame_rate > 0.0) {
        config.frame_rate_hz = frame_rate;
    }

    const double exposure = snapshot.get_double("camera.exposure_us", -1.0);
    if (exposure >= 0.0) {
        config.exposure_us = exposure;
    }

    const double gain = snapshot.get_double("camera.gain_db", -1.0);
    if (gain >= 0.0) {
        config.gain_db = gain;
    }

    const std::string trigger_text = snapshot.get_string("camera.trigger_mode", "off");
    const std::optional<TriggerMode> trigger = parse_trigger_mode(trigger_text);
    if (!trigger.has_value()) {
        return invalid<CameraConfig>("camera.trigger_mode: unknown value '" + trigger_text + "'");
    }
    config.trigger.mode = *trigger;

    const std::string activation_text =
        snapshot.get_string("camera.trigger_activation", "rising_edge");
    const std::optional<TriggerActivation> activation = parse_trigger_activation(activation_text);
    if (!activation.has_value()) {
        return invalid<CameraConfig>("camera.trigger_activation: unknown value '" +
                                     activation_text + "'");
    }
    config.trigger.activation = *activation;

    config.binning_horizontal =
        static_cast<std::uint32_t>(snapshot.get_int("camera.binning_horizontal", 0));
    config.binning_vertical =
        static_cast<std::uint32_t>(snapshot.get_int("camera.binning_vertical", 0));
    config.decimation_horizontal =
        static_cast<std::uint32_t>(snapshot.get_int("camera.decimation_horizontal", 0));
    config.decimation_vertical =
        static_cast<std::uint32_t>(snapshot.get_int("camera.decimation_vertical", 0));

    config.frame_rate_enable = snapshot.get_bool("camera.frame_rate_enable", true);

    const std::string exposure_auto_text = snapshot.get_string("camera.exposure_auto", "off");
    const std::optional<AutoMode> exposure_auto = parse_auto_mode(exposure_auto_text);
    if (!exposure_auto.has_value()) {
        return invalid<CameraConfig>("camera.exposure_auto: unknown value '" + exposure_auto_text +
                                     "'");
    }
    config.exposure_auto = *exposure_auto;
    const double exposure_lower = snapshot.get_double("camera.exposure_auto_lower_us", -1.0);
    if (exposure_lower >= 0.0) {
        config.exposure_auto_lower_us = exposure_lower;
    }
    const double exposure_upper = snapshot.get_double("camera.exposure_auto_upper_us", -1.0);
    if (exposure_upper >= 0.0) {
        config.exposure_auto_upper_us = exposure_upper;
    }

    const std::string gain_auto_text = snapshot.get_string("camera.gain_auto", "off");
    const std::optional<AutoMode> gain_auto = parse_auto_mode(gain_auto_text);
    if (!gain_auto.has_value()) {
        return invalid<CameraConfig>("camera.gain_auto: unknown value '" + gain_auto_text + "'");
    }
    config.gain_auto = *gain_auto;
    const double gain_lower = snapshot.get_double("camera.gain_auto_lower_db", -1.0);
    if (gain_lower >= 0.0) {
        config.gain_auto_lower_db = gain_lower;
    }
    const double gain_upper = snapshot.get_double("camera.gain_auto_upper_db", -1.0);
    if (gain_upper >= 0.0) {
        config.gain_auto_upper_db = gain_upper;
    }

    const std::string trigger_source_text = snapshot.get_string("camera.trigger_source", "");
    if (!trigger_source_text.empty()) {
        const std::optional<TriggerMode> source = parse_trigger_mode(trigger_source_text);
        if (!source.has_value() || *source == TriggerMode::kOff) {
            return invalid<CameraConfig>("camera.trigger_source: unknown value '" +
                                         trigger_source_text + "'");
        }
        config.trigger.source = *source;
    }

    const double debounce = snapshot.get_double("camera.trigger_debounce_us", -1.0);
    if (debounce >= 0.0) {
        config.trigger.debounce_us = debounce;
    }

    config.buffer_count = static_cast<std::uint32_t>(snapshot.get_int("camera.buffer_count", 4));
    config.sdk_node_count =
        static_cast<std::uint32_t>(snapshot.get_int("camera.sdk_node_count", 5));
    config.pool_memory_limit_bytes =
        static_cast<std::size_t>(snapshot.get_int("camera.pool_memory_limit_bytes", 0));

    config.packet_size = static_cast<std::uint32_t>(snapshot.get_int("camera.packet_size", 0));
    const std::int64_t inter_packet = snapshot.get_int("camera.inter_packet_delay_us", -1);
    if (inter_packet >= 0) {
        config.inter_packet_delay_us = static_cast<std::uint32_t>(inter_packet);
    }
    const std::int64_t heartbeat = snapshot.get_int("camera.heartbeat_timeout_ms", -1);
    if (heartbeat >= 0) {
        config.heartbeat_timeout_ms = static_cast<std::uint32_t>(heartbeat);
    }
    const std::int64_t net_export = snapshot.get_int("camera.net_export", -1);
    if (net_export >= 0) {
        config.net_export = net_export;
    }

    config.enable_ptp = snapshot.get_bool("camera.enable_ptp", false);

    const std::string timestamp_source_text =
        snapshot.get_string("camera.timestamp_source", "auto");
    const std::optional<TimestampSource> timestamp_source =
        parse_timestamp_source(timestamp_source_text);
    if (!timestamp_source.has_value()) {
        return invalid<CameraConfig>("camera.timestamp_source: unknown value '" +
                                     timestamp_source_text + "'");
    }
    config.timestamp_source = *timestamp_source;

    const std::int64_t device_offset = snapshot.get_int("camera.device_to_host_offset_ns", 0);
    if (device_offset != 0) {
        config.device_to_host_offset_ns = device_offset;
    }
    const double exposure_latency = snapshot.get_double("camera.exposure_to_host_latency_ns", -1.0);
    if (exposure_latency >= 0.0) {
        config.exposure_to_host_latency_ns = exposure_latency;
    }

    config.allow_unsynced_stamp = snapshot.get_bool("camera.allow_unsynced_stamp", true);
    config.frame_id = snapshot.get_string("camera.frame_id", "camera");

    if (config.trigger.mode != TriggerMode::kOff && config.frame_rate_hz.has_value()) {
        return invalid<CameraConfig>(
            "camera.frame_rate_hz must be unset (0) when hardware/software trigger is enabled");
    }
    if (config.trigger.source.has_value()) {
        if (config.trigger.mode == TriggerMode::kOff) {
            return invalid<CameraConfig>(
                "camera.trigger_source requires camera.trigger_mode to be software or lineN");
        }
        if (*config.trigger.source != config.trigger.mode) {
            return invalid<CameraConfig>(
                "camera.trigger_source must match camera.trigger_mode when both are set");
        }
    }
    if (config.exposure_auto_lower_us.has_value() && config.exposure_auto_upper_us.has_value() &&
        *config.exposure_auto_lower_us > *config.exposure_auto_upper_us) {
        return invalid<CameraConfig>(
            "camera.exposure_auto_lower_us must not exceed camera.exposure_auto_upper_us");
    }
    if (config.gain_auto_lower_db.has_value() && config.gain_auto_upper_db.has_value() &&
        *config.gain_auto_lower_db > *config.gain_auto_upper_db) {
        return invalid<CameraConfig>(
            "camera.gain_auto_lower_db must not exceed camera.gain_auto_upper_db");
    }
    if (config.selector.transport == Transport::kUsb3 && config.selector.serial.empty()) {
        return invalid<CameraConfig>("camera.serial is required for USB3 transport");
    }
    if (config.selector.transport == Transport::kGigE && config.selector.serial.empty() &&
        config.selector.ip_address.empty()) {
        return invalid<CameraConfig>(
            "camera.serial or camera.ip_address is required for GigE transport");
    }
    if (config.selector.transport == Transport::kAny && config.selector.serial.empty() &&
        config.selector.user_defined_name.empty() && config.selector.ip_address.empty() &&
        config.selector.model.empty()) {
        return invalid<CameraConfig>(
            "no camera selector configured (serial / user_defined_name / model / ip_address)");
    }
    if (config.buffer_count == 0 || config.sdk_node_count == 0) {
        return invalid<CameraConfig>(
            "camera.buffer_count and camera.sdk_node_count must be positive");
    }

    return Result<CameraConfig>::success(std::move(config));
}

std::optional<bool> tuning_key_spec(const param::ParamSchema& schema, std::string_view name) {
    const param::ParamSpec* spec = schema.find(name);
    if (spec == nullptr) {
        return std::nullopt;
    }
    return spec->hot_reloadable;
}

namespace {

/// @brief 把时长/标量写进双层 optional；负值表示「清除」（外层有值、内层空）。
void assign_optional_double(std::optional<std::optional<double>>& target, double value) {
    target = value < 0.0 ? std::optional<double>{} : std::optional<double>(value);
}

/// @brief 把绝对量写进双层 optional；负值表示「清除」。
void assign_optional_int(std::optional<std::optional<std::int64_t>>& target, std::int64_t value) {
    target = value < 0 ? std::optional<std::int64_t>{} : std::optional<std::int64_t>(value);
}

} // namespace

Result<CameraTuning>
bind_camera_tuning(const param::ParamSchema& schema,
                   const std::vector<param::ParamManager::ParamChange>& changes) {
    CameraTuning tuning;

    for (const auto& change : changes) {
        const std::string_view key(change.name);
        if (key.substr(0, 7) != "camera.") {
            continue;
        }
        const param::ParamSpec* spec = schema.find(key);
        if (spec == nullptr) {
            continue;
        }
        if (!spec->hot_reloadable) {
            return invalid<CameraTuning>("parameter '" + change.name +
                                         "' is not hot reloadable; reject the whole batch");
        }

        const std::string_view field = key.substr(7);

        if (!change.new_value.is_valid()) {
            // 显式「未设置」：清空对应字段，交由驱动恢复自动/不限制。
            if (field == "frame_rate_hz") {
                tuning.frame_rate_hz = std::optional<double>{};
            } else if (field == "exposure_us") {
                tuning.exposure_us = std::optional<double>{};
            } else if (field == "exposure_auto_lower_us") {
                tuning.exposure_auto_lower_us = std::optional<double>{};
            } else if (field == "exposure_auto_upper_us") {
                tuning.exposure_auto_upper_us = std::optional<double>{};
            } else if (field == "gain_db") {
                tuning.gain_db = std::optional<double>{};
            } else if (field == "gain_auto_lower_db") {
                tuning.gain_auto_lower_db = std::optional<double>{};
            } else if (field == "gain_auto_upper_db") {
                tuning.gain_auto_upper_db = std::optional<double>{};
            } else if (field == "trigger_debounce_us") {
                tuning.trigger_debounce_us = std::optional<double>{};
            } else if (field == "device_to_host_offset_ns") {
                tuning.device_to_host_offset_ns = std::optional<std::int64_t>{};
            } else if (field == "exposure_to_host_latency_ns") {
                tuning.exposure_to_host_latency_ns = std::optional<double>{};
            }
            continue;
        }

        if (field == "frame_rate_hz") {
            assign_optional_double(tuning.frame_rate_hz, change.new_value.as_double());
        } else if (field == "exposure_us") {
            assign_optional_double(tuning.exposure_us, change.new_value.as_double());
        } else if (field == "gain_db") {
            assign_optional_double(tuning.gain_db, change.new_value.as_double());
        } else if (field == "exposure_auto_lower_us") {
            assign_optional_double(tuning.exposure_auto_lower_us, change.new_value.as_double());
        } else if (field == "exposure_auto_upper_us") {
            assign_optional_double(tuning.exposure_auto_upper_us, change.new_value.as_double());
        } else if (field == "gain_auto_lower_db") {
            assign_optional_double(tuning.gain_auto_lower_db, change.new_value.as_double());
        } else if (field == "gain_auto_upper_db") {
            assign_optional_double(tuning.gain_auto_upper_db, change.new_value.as_double());
        } else if (field == "trigger_debounce_us") {
            assign_optional_double(tuning.trigger_debounce_us, change.new_value.as_double());
        } else if (field == "exposure_to_host_latency_ns") {
            assign_optional_double(tuning.exposure_to_host_latency_ns,
                                   change.new_value.as_double());
        } else if (field == "device_to_host_offset_ns") {
            assign_optional_int(tuning.device_to_host_offset_ns, change.new_value.as_int());
        } else if (field == "exposure_auto") {
            const auto mode = parse_auto_mode(change.new_value.as_string());
            if (!mode.has_value()) {
                return invalid<CameraTuning>("camera.exposure_auto: unknown value");
            }
            tuning.exposure_auto = *mode;
        } else if (field == "gain_auto") {
            const auto mode = parse_auto_mode(change.new_value.as_string());
            if (!mode.has_value()) {
                return invalid<CameraTuning>("camera.gain_auto: unknown value");
            }
            tuning.gain_auto = *mode;
        } else if (field == "timestamp_source") {
            const auto source = parse_timestamp_source(change.new_value.as_string());
            if (!source.has_value()) {
                return invalid<CameraTuning>("camera.timestamp_source: unknown value");
            }
            tuning.timestamp_source = *source;
        } else if (field == "allow_unsynced_stamp") {
            tuning.allow_unsynced_stamp = change.new_value.as_bool();
        } else if (field == "frame_id") {
            tuning.frame_id = change.new_value.as_string();
        } else if (field == "frame_rate_enable") {
            // CameraTuning 没有 frame_rate_enable 字段：驱动经 frame_rate_hz 的
            // 有值/清除表达同一含义。此处放行热加载但仍返回空修改。
            continue;
        }
    }

    return tuning;
}

Result<LidarConfig> bind_lidar_config(const param::ParamSnapshot& snapshot) {
    LidarConfig config;

    config.selector.serial = snapshot.get_string("lidar.serial", "");
    config.selector.user_defined_name = snapshot.get_string("lidar.user_defined_name", "");
    config.selector.model = snapshot.get_string("lidar.model", "");
    config.selector.ip_address = snapshot.get_string("lidar.ip_address", "");
    config.selector.index = static_cast<std::uint32_t>(snapshot.get_int("lidar.index", 0));

    const std::string transport_text = snapshot.get_string("lidar.transport", "any");
    const std::optional<Transport> transport = parse_transport(transport_text);
    if (!transport.has_value()) {
        return invalid<LidarConfig>("lidar.transport: unknown value '" + transport_text + "'");
    }
    if (*transport == Transport::kUsb3) {
        return invalid<LidarConfig>("lidar.transport: Livox is Ethernet-only");
    }
    config.selector.transport = *transport;

    config.host_ip = snapshot.get_string("lidar.host_ip", "");
    config.config_json_path = snapshot.get_string("lidar.config_json_path", "");
    config.runtime_dir = snapshot.get_string("lidar.runtime_dir", "");

    const std::string data_type_text = snapshot.get_string("lidar.data_type", "high");
    const std::optional<LidarConfig::PointDataType> data_type = parse_data_type(data_type_text);
    if (!data_type.has_value()) {
        return invalid<LidarConfig>("lidar.data_type: unknown value '" + data_type_text + "'");
    }
    config.data_type = *data_type;

    const std::string scan_text = snapshot.get_string("lidar.scan_pattern", "non_repetitive");
    const std::optional<LidarConfig::ScanPattern> scan = parse_scan_pattern(scan_text);
    if (!scan.has_value()) {
        return invalid<LidarConfig>("lidar.scan_pattern: unknown value '" + scan_text + "'");
    }
    config.scan_pattern = *scan;

    config.dual_emit = snapshot.get_bool("lidar.dual_emit", false);
    config.imu_enabled = snapshot.get_bool("lidar.imu_enabled", true);

    const std::int64_t line_num = snapshot.get_int("lidar.line_num", 0);
    if (line_num > 0) {
        config.line_num = static_cast<std::uint8_t>(line_num);
    }

    config.packet_ring_slots =
        static_cast<std::uint32_t>(snapshot.get_int("lidar.packet_ring_slots", 4096));
    config.max_packet_bytes =
        static_cast<std::uint32_t>(snapshot.get_int("lidar.max_packet_bytes", 1500));
    config.point_buffer_capacity =
        static_cast<std::uint32_t>(snapshot.get_int("lidar.point_buffer_capacity", 200000));
    config.frame_buffer_count =
        static_cast<std::uint32_t>(snapshot.get_int("lidar.frame_buffer_count", 3));
    config.frame_duration_ms =
        static_cast<std::uint32_t>(snapshot.get_int("lidar.frame_duration_ms", 100));
    config.frame_timeout_ms =
        static_cast<std::uint32_t>(snapshot.get_int("lidar.frame_timeout_ms", 200));
    config.frame_id = snapshot.get_string("lidar.frame_id", "lidar");

    if (config.selector.ip_address.empty()) {
        return invalid<LidarConfig>("lidar.ip_address is required");
    }
    if (config.host_ip.empty()) {
        return invalid<LidarConfig>("lidar.host_ip is required");
    }
    if (config.packet_ring_slots == 0 || config.max_packet_bytes < 36 ||
        config.point_buffer_capacity == 0 || config.frame_buffer_count == 0 ||
        config.frame_duration_ms == 0 || config.frame_timeout_ms == 0) {
        return invalid<LidarConfig>("lidar buffer/timeout values must be positive");
    }

    return Result<LidarConfig>::success(std::move(config));
}

} // namespace diesel::platform::adapted

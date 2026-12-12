#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <optional>
#include <string>

#include "hikvision/mvs_nodes.hpp"
#include "mock_mvs_api.hpp"

namespace diesel::platform::driver::hikvision {
namespace {

namespace node = detail::node;

/**
 * @brief 把驱动会写的节点按**真实 MVS/GenICam 类型**登记到 mock。
 *
 * 现场踩过的两类缺陷都源于「驱动按错的接口类型写节点」：`GevIEEE1588` 是枚举却用
 * `set_bool` 写，`LineDebouncerTime` 是整型却用 `set_float` 写。没有这层登记时，
 * mock 对任何 `set_*` 都返回成功，OFF 构建永远发现不了。类型依据 GenICam SFNC /
 * MVS SDK 手册；无法本地确认的项列在 driver_hikvision.md 的实机验证清单里。
 */
void register_real_node_kinds(test::MockMvsApi& api) {
    const auto as_int = [&api](std::string_view name) {
        api.node_kinds.emplace(std::string(name), "int");
    };
    const auto as_float = [&api](std::string_view name) {
        api.node_kinds.emplace(std::string(name), "float");
    };
    const auto as_bool = [&api](std::string_view name) {
        api.node_kinds.emplace(std::string(name), "bool");
    };
    const auto as_enum = [&api](std::string_view name) {
        api.node_kinds.emplace(std::string(name), "enum");
    };

    as_int(node::kWidth);
    as_int(node::kHeight);
    as_int(node::kOffsetX);
    as_int(node::kOffsetY);
    as_int(node::kBinningHorizontal);
    as_int(node::kBinningVertical);
    as_int(node::kDecimationHorizontal);
    as_int(node::kDecimationVertical);
    as_enum(node::kPixelFormat);
    // AcquisitionFrameRateEnable 是 Boolean 节点（开/关帧率上限），不是枚举。
    as_bool(node::kFrameRateEnable);
    as_float(node::kFrameRate);
    as_enum(node::kExposureAuto);
    as_float(node::kExposureTime);
    as_float(node::kExposureLowerLimit);
    as_float(node::kExposureUpperLimit);
    as_enum(node::kGainAuto);
    as_float(node::kGain);
    as_float(node::kGainLowerLimit);
    as_float(node::kGainUpperLimit);
    as_enum(node::kTriggerMode);
    as_enum(node::kTriggerSource);
    as_enum(node::kTriggerActivation);
    as_int(node::kLineDebouncerTime);
    as_enum(node::kPtpEnable);
    as_enum(node::kPtpStatus);
    as_int(node::kPacketSize);
    as_int(node::kPacketDelay);
    as_int(node::kHeartbeatTimeout);
    as_int(node::kDeviceTicksFrequency);
    as_int(node::kGevTimestampTickFrequency);
    as_int(node::kTimestampTickFrequency);
}

/// @brief 每个用例独立一份 mock，避免写入记录互相污染。
struct MappingFixture {
    test::MockMvsApi api;
    std::uint32_t optional_errors = 0;

    MappingFixture() {
        register_real_node_kinds(api);
    }

    Result<void> apply(const adapted::CameraConfig& config) {
        return detail::apply_config(api, nullptr, config, optional_errors);
    }

    Result<void> tune(const adapted::CameraTuning& tuning) {
        return detail::apply_tuning(api, nullptr, tuning);
    }

    /// @brief 某节点最后一次写入是否等于给定字符串。
    bool wrote(std::string_view node_name, const std::string& value) {
        return api.last_write(node_name) == std::optional<std::string>(value);
    }

    bool touched(std::string_view node_name) {
        return api.last_write(node_name).has_value();
    }

    /// @brief 某节点最后一次写入是否走了给定接口类型。
    bool wrote_as(std::string_view node_name, const std::string& kind) {
        return api.last_write_kind(node_name) == std::optional<std::string>(kind);
    }
};

/**
 * @brief 几何：非 0 的分辨率下发；其余字段 0 表示「保留设备值」必须跳过。
 */
TEST(HikvisionConfigMapping, GeometryWritesResolutionAndSkipsZeroOptionals) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;

    const auto status = fixture.apply(config);

    ASSERT_TRUE(status.ok()) << status.error().message;
    EXPECT_TRUE(fixture.wrote(node::kWidth, "720"));
    EXPECT_TRUE(fixture.wrote(node::kHeight, "540"));
    EXPECT_TRUE(fixture.wrote(node::kPixelFormat, "BayerRG8"));
    EXPECT_FALSE(fixture.touched(node::kOffsetX));
    EXPECT_FALSE(fixture.touched(node::kOffsetY));
    EXPECT_FALSE(fixture.touched(node::kBinningHorizontal));
    EXPECT_FALSE(fixture.touched(node::kDecimationVertical));
}

/**
 * @brief `width`/`height` 为 0 时不得写 `Width`/`Height`。
 *
 * `CameraConfig` 用 0 表示「保留设备当前值」，而裸写 0 会让 MVS 返回
 * `MV_E_GC_RANGE`（实测 0x80000102），导致不带分辨率的配置永远打不开设备。
 */
TEST(HikvisionConfigMapping, GeometrySkipsZeroResolution) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 0;
    config.height = 0;

    const auto status = fixture.apply(config);

    ASSERT_TRUE(status.ok()) << status.error().message;
    EXPECT_FALSE(fixture.touched(node::kWidth));
    EXPECT_FALSE(fixture.touched(node::kHeight));
}

/// @brief 非 0 的 ROI/抽降采样项必须落到对应节点。
TEST(HikvisionConfigMapping, GeometryWritesRoiAndSampling) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 640;
    config.height = 480;
    config.offset_x = 8;
    config.offset_y = 16;
    config.binning_horizontal = 2;
    config.binning_vertical = 4;
    config.decimation_horizontal = 2;
    config.decimation_vertical = 3;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kOffsetX, "8"));
    EXPECT_TRUE(fixture.wrote(node::kOffsetY, "16"));
    EXPECT_TRUE(fixture.wrote(node::kBinningHorizontal, "2"));
    EXPECT_TRUE(fixture.wrote(node::kBinningVertical, "4"));
    EXPECT_TRUE(fixture.wrote(node::kDecimationHorizontal, "2"));
    EXPECT_TRUE(fixture.wrote(node::kDecimationVertical, "3"));
}

/// @brief 所有 8 位格式都要映射到 MVS 枚举名。
TEST(HikvisionConfigMapping, MapsEverySupportedPixelFormat) {
    struct Case {
        adapted::PixelFormat format;
        const char* name;
    };
    const Case cases[] = {
        {adapted::PixelFormat::kMono8, "Mono8"},
        {adapted::PixelFormat::kBayerRG8, "BayerRG8"},
        {adapted::PixelFormat::kBayerGR8, "BayerGR8"},
        {adapted::PixelFormat::kBayerGB8, "BayerGB8"},
        {adapted::PixelFormat::kBayerBG8, "BayerBG8"},
    };

    for (const auto& item : cases) {
        MappingFixture fixture;
        adapted::CameraConfig config;
        config.width = 1;
        config.height = 1;
        config.pixel_format = item.format;

        ASSERT_TRUE(fixture.apply(config).ok()) << item.name;
        EXPECT_TRUE(fixture.wrote(node::kPixelFormat, item.name)) << item.name;
    }
}

/**
 * @brief 映射域 ⇔ `is_supported_pixel_format()` 的不变式。
 *
 * 遍历 `types.hpp` 的 [`kPixelFormatCount`/`pixel_format_at()`] 枚举表：
 * - `is_supported_pixel_format()` 为 true 的格式，`to_mvs_pixel_format()` 必须非空
 *   （否则 open() 会把本该能用的格式拒掉）；
 * - 为 false 的格式必须为空（否则会写出帧池解释不了的 `PixelFormat`）。
 *
 * 这条把「文档枚举 / 配置键 / 驱动映射」三方的集合关系钉在 enum 表上：新增枚举值时
 * 漏改驱动映射会立刻红。8 位 Mono/Bayer 共 5 个，来源 `types.hpp` 的首期支持范围。
 */
TEST(HikvisionConfigMapping, PixelFormatMapMatchesSupportedSet) {
    EXPECT_EQ(adapted::kPixelFormatCount, 12U);
    std::size_t supported = 0;
    for (std::size_t index = 0; index < adapted::kPixelFormatCount; ++index) {
        const adapted::PixelFormat format = adapted::pixel_format_at(index);
        const bool expected = adapted::is_supported_pixel_format(format);
        const std::string_view mapped = detail::to_mvs_pixel_format(format);
        EXPECT_EQ(!mapped.empty(), expected) << adapted::to_string(format);
        if (expected) {
            ++supported;
        }
    }
    EXPECT_EQ(supported, 5U);
}

/**
 * @brief 10/12 位与彩色格式在驱动写入期拒绝，不把未知语义传给设备。
 *
 * 可达性（B4-4）：core 的 binder 只校验取值属于 `PixelFormat` 枚举，`kMono12` 能
 * 正常绑定；`is_supported_pixel_format(kMono12)` 为 false，因此这里必然命中，
 * 且 `PixelFormat` 节点一次都不会被碰。
 */
TEST(HikvisionConfigMapping, RejectsUnsupportedPixelFormat) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.pixel_format = adapted::PixelFormat::kMono12;

    const auto status = fixture.apply(config);

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kUnsupportedFormat);
    EXPECT_FALSE(fixture.touched(node::kPixelFormat));
}

/// @brief 帧率：使能位总是写，频率只在配置了才写。
TEST(HikvisionConfigMapping, FrameRateWritesEnableFlagThenValue) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.frame_rate_enable = true;
    config.frame_rate_hz = 100.0;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kFrameRateEnable, "true"));
    const auto rate = fixture.api.last_write(node::kFrameRate);
    ASSERT_TRUE(rate.has_value());
    EXPECT_NE(rate->find("100"), std::string::npos);
}

/// @brief 不配置帧率时不得写 `AcquisitionFrameRate`（否则会覆盖设备默认值）。
TEST(HikvisionConfigMapping, FrameRateValueOmittedWhenUnset) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.frame_rate_enable = false;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kFrameRateEnable, "false"));
    EXPECT_FALSE(fixture.touched(node::kFrameRate));
}

/// @brief 自动曝光模式下仍下发手动值，便于后续切回手动时沿用。
TEST(HikvisionConfigMapping, ExposureAutoWritesLimits) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.exposure_auto = adapted::AutoMode::kContinuous;
    config.exposure_us = 5000.0;
    config.exposure_auto_lower_us = 100.0;
    config.exposure_auto_upper_us = 9000.0;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kExposureAuto, "Continuous"));
    EXPECT_TRUE(fixture.touched(node::kExposureLowerLimit));
    EXPECT_TRUE(fixture.touched(node::kExposureUpperLimit));
}

/**
 * @brief 自动曝光非 off 时不下发 `camera.exposure_us`（B4-2 口径）。
 *
 * 文档、schema description 与驱动三方一致地说「设备接管曝光」；既然设备会立刻覆盖
 * `ExposureTime`，就不该再写一个只是噪声的值。切回 off 时以配置值为准，
 * 见 `SwitchingBackToManualWritesConfiguredExposure`。
 */
TEST(HikvisionConfigMapping, ExposureAutoSkipsManualValue) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.exposure_auto = adapted::AutoMode::kContinuous;
    config.exposure_us = 5000.0;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kExposureAuto, "Continuous"));
    EXPECT_FALSE(fixture.touched(node::kExposureTime));
}

/// @brief 运行期从自动切回手动：写入配置文件里的曝光时间，而不是设备当时的值。
TEST(HikvisionConfigMapping, SwitchingBackToManualWritesConfiguredExposure) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.exposure_auto = adapted::AutoMode::kContinuous;
    config.exposure_us = 5000.0;
    ASSERT_TRUE(fixture.apply(config).ok());

    adapted::CameraTuning tuning;
    tuning.exposure_us = 2500.0;
    ASSERT_TRUE(fixture.tune(tuning).ok());

    EXPECT_TRUE(fixture.wrote(node::kExposureTime, "2500.000000"));
}

/// @brief 手动曝光模式只写 `ExposureAuto=Off` 与曝光时间，不碰上下限。
TEST(HikvisionConfigMapping, ManualExposureSkipsAutoLimits) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.exposure_auto = adapted::AutoMode::kOff;
    config.exposure_us = 5000.0;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kExposureAuto, "Off"));
    EXPECT_TRUE(fixture.touched(node::kExposureTime));
    EXPECT_FALSE(fixture.touched(node::kExposureLowerLimit));
}

/// @brief 增益与曝光同构：`GainAuto` 加手动值加自动上下限。
TEST(HikvisionConfigMapping, GainWritesAutoAndLimits) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.gain_auto = adapted::AutoMode::kOnce;
    config.gain_db = 12.5;
    config.gain_auto_lower_db = 0.0;
    config.gain_auto_upper_db = 24.0;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kGainAuto, "Once"));
    EXPECT_TRUE(fixture.touched(node::kGain));
    EXPECT_TRUE(fixture.touched(node::kGainLowerLimit));
    EXPECT_TRUE(fixture.touched(node::kGainUpperLimit));
}

/// @brief 触发关闭时只写 `TriggerMode=Off`，不得残留 Software/Line 配置。
TEST(HikvisionConfigMapping, TriggerOffWritesOnlyMode) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.trigger.mode = adapted::TriggerMode::kOff;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kTriggerMode, "Off"));
    EXPECT_FALSE(fixture.touched(node::kTriggerSource));
    EXPECT_FALSE(fixture.touched(node::kTriggerActivation));
}

/// @brief 软触发没有物理线路，不该写激活沿与去抖。
TEST(HikvisionConfigMapping, SoftwareTriggerSkipsLineNodes) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.trigger.mode = adapted::TriggerMode::kSoftware;
    config.trigger.activation = adapted::TriggerActivation::kFallingEdge;
    config.trigger.debounce_us = 50.0;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kTriggerMode, "On"));
    EXPECT_TRUE(fixture.wrote(node::kTriggerSource, "Software"));
    EXPECT_FALSE(fixture.touched(node::kTriggerActivation));
    EXPECT_FALSE(fixture.touched(node::kLineDebouncerTime));
}

/// @brief 线路触发要写全：模式、源、沿、去抖。
TEST(HikvisionConfigMapping, LineTriggerWritesActivationAndDebounce) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.trigger.mode = adapted::TriggerMode::kLine1;
    config.trigger.activation = adapted::TriggerActivation::kFallingEdge;
    config.trigger.debounce_us = 50.0;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kTriggerMode, "On"));
    EXPECT_TRUE(fixture.wrote(node::kTriggerSource, "Line1"));
    EXPECT_TRUE(fixture.wrote(node::kTriggerActivation, "FallingEdge"));
    // LineDebouncerTime 是整型节点，单位 µs；必须按 set_int 写 "50"，不能按 float 写 "50.000000"。
    EXPECT_TRUE(fixture.wrote(node::kLineDebouncerTime, "50"));
    EXPECT_TRUE(fixture.wrote_as(node::kLineDebouncerTime, "int"));
}

/// @brief 去抖的非整数微秒按最近整数写入（整数节点没有小数位，不能截断成 0）。
TEST(HikvisionConfigMapping, LineTriggerRoundsDebounceToNearestInteger) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.trigger.mode = adapted::TriggerMode::kLine0;
    config.trigger.debounce_us = 50.6;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kLineDebouncerTime, "51"));
    EXPECT_TRUE(fixture.wrote_as(node::kLineDebouncerTime, "int"));
}

/// @brief 负的去抖（含 NaN/Inf）只能是参数错误，不能转成整数写下去。
TEST(HikvisionConfigMapping, NegativeDebounceIsInvalidArgument) {
    for (const double debounce_us : {-1.0, std::numeric_limits<double>::quiet_NaN(),
                                     std::numeric_limits<double>::infinity()}) {
        MappingFixture fixture;
        adapted::CameraConfig config;
        config.width = 720;
        config.height = 540;
        config.trigger.mode = adapted::TriggerMode::kLine0;
        config.trigger.debounce_us = debounce_us;

        const auto status = fixture.apply(config);

        ASSERT_FALSE(status.ok()) << debounce_us;
        EXPECT_EQ(status.error().code, ErrorCode::kInvalidArgument) << debounce_us;
        EXPECT_FALSE(fixture.touched(node::kLineDebouncerTime)) << debounce_us;
    }
}

/// @brief `trigger.source` 显式覆盖 `trigger.mode` 推导出的线路。
TEST(HikvisionConfigMapping, ExplicitTriggerSourceWins) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.trigger.mode = adapted::TriggerMode::kLine0;
    config.trigger.source = adapted::TriggerMode::kLine3;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_TRUE(fixture.wrote(node::kTriggerSource, "Line3"));
}

/// @brief GigE 调优项全部下发。
TEST(HikvisionConfigMapping, GigEOptionalNodesApplied) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.packet_size = 9000;
    config.inter_packet_delay_us = 0;
    config.heartbeat_timeout_ms = 3000;
    config.enable_ptp = true;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_EQ(fixture.optional_errors, 0U);
    EXPECT_TRUE(fixture.wrote(node::kPacketSize, "9000"));
    EXPECT_TRUE(fixture.wrote(node::kPacketDelay, "0"));
    EXPECT_TRUE(fixture.wrote(node::kHeartbeatTimeout, "3000"));
    // GevIEEE1588 是枚举（Off/On），过去用 set_bool 写 "true" 会被 MVS 以节点类型不符拒绝，
    // 随后 GevIEEE1588Status 永远不是 Slave，kPtp 时间戳整条路径不可达。
    EXPECT_TRUE(fixture.wrote(node::kPtpEnable, "On"));
    EXPECT_TRUE(fixture.wrote_as(node::kPtpEnable, "enum"));
}

/// @brief `enable_ptp=false` 不写 `GevIEEE1588`（默认值，避免每台相机多一次多余写）。
TEST(HikvisionConfigMapping, PtpDisabledWritesNothing) {
    MappingFixture fixture;
    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.enable_ptp = false;

    ASSERT_TRUE(fixture.apply(config).ok());
    EXPECT_FALSE(fixture.touched(node::kPtpEnable));
}

/**
 * @brief 可选节点写失败只计数，不阻断 open。
 *
 * 现场网卡与相机型号差异大（例如 USB3 相机没有 `GevIEEE1588`），把这些当成致命
 * 错误会让相机整体不可用。
 */
TEST(HikvisionConfigMapping, OptionalNodeFailuresAreCountedNotFatal) {
    MappingFixture fixture;
    fixture.api.failing_nodes.emplace(std::string(node::kPacketSize),
                                      adapted::mvs_error::kAccessDenied);
    fixture.api.failing_nodes.emplace(std::string(node::kPtpEnable), adapted::mvs_error::kSupport);

    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;
    config.packet_size = 9000;
    config.enable_ptp = true;

    const auto status = fixture.apply(config);

    ASSERT_TRUE(status.ok()) << status.error().message;
    EXPECT_EQ(fixture.optional_errors, 2U);
}

/// @brief 语义相关的节点写失败必须让 open 整体失败。
TEST(HikvisionConfigMapping, RequiredNodeFailureAborts) {
    MappingFixture fixture;
    fixture.api.failing_nodes.emplace(std::string(node::kWidth), adapted::mvs_error::kAccessDenied);

    adapted::CameraConfig config;
    config.width = 720;
    config.height = 540;

    const auto status = fixture.apply(config);

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kPermissionDenied);
}

/// @brief 空 tuning 不得产生任何设备写入。
TEST(HikvisionConfigMapping, EmptyTuningWritesNothing) {
    MappingFixture fixture;

    ASSERT_TRUE(fixture.tune(adapted::CameraTuning{}).ok());
    EXPECT_TRUE(fixture.api.snapshot_writes().empty());
}

/// @brief 内层空 = 清除限速：关掉帧率使能而不是写 0。
TEST(HikvisionConfigMapping, TuningClearsFrameRateByDisabling) {
    MappingFixture fixture;
    adapted::CameraTuning tuning;
    tuning.frame_rate_hz = std::optional<double>{};

    ASSERT_TRUE(fixture.tune(tuning).ok());
    EXPECT_TRUE(fixture.wrote(node::kFrameRateEnable, "false"));
    EXPECT_FALSE(fixture.touched(node::kFrameRate));
}

/// @brief 内层空 = 交回自动曝光。
TEST(HikvisionConfigMapping, TuningRestoresAutoExposure) {
    MappingFixture fixture;
    adapted::CameraTuning tuning;
    tuning.exposure_us = std::optional<double>{};

    ASSERT_TRUE(fixture.tune(tuning).ok());
    EXPECT_TRUE(fixture.wrote(node::kExposureAuto, "Continuous"));
}

/// @brief 内层空 = 交回自动增益。
TEST(HikvisionConfigMapping, TuningRestoresAutoGain) {
    MappingFixture fixture;
    adapted::CameraTuning tuning;
    tuning.gain_db = std::optional<double>{};

    ASSERT_TRUE(fixture.tune(tuning).ok());
    EXPECT_TRUE(fixture.wrote(node::kGainAuto, "Continuous"));
}

/// @brief 运行期改曝光：只写 `ExposureTime`，不动自动模式。
TEST(HikvisionConfigMapping, TuningExposureWritesValueOnly) {
    MappingFixture fixture;
    adapted::CameraTuning tuning;
    tuning.exposure_us = std::optional<double>(2500.0);

    ASSERT_TRUE(fixture.tune(tuning).ok());
    const auto exposure = fixture.api.last_write(node::kExposureTime);
    ASSERT_TRUE(exposure.has_value());
    EXPECT_NE(exposure->find("2500"), std::string::npos);
    EXPECT_FALSE(fixture.touched(node::kExposureAuto));
}

/// @brief 运行期去抖为 0 时明确写 0，而不是跳过。
TEST(HikvisionConfigMapping, TuningDebounceZeroIsWritten) {
    MappingFixture fixture;
    adapted::CameraTuning tuning;
    tuning.trigger_debounce_us = std::optional<double>{};

    ASSERT_TRUE(fixture.tune(tuning).ok());
    // 内层空 = 明确写 0（整型节点，set_int "0"），不是跳过。
    EXPECT_TRUE(fixture.wrote(node::kLineDebouncerTime, "0"));
    EXPECT_TRUE(fixture.wrote_as(node::kLineDebouncerTime, "int"));
}

/// @brief 运行期负去抖同样返回 `kInvalidArgument`。
TEST(HikvisionConfigMapping, TuningNegativeDebounceIsInvalidArgument) {
    MappingFixture fixture;
    adapted::CameraTuning tuning;
    tuning.trigger_debounce_us = std::optional<double>{-5.0};

    const auto status = fixture.tune(tuning);

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kInvalidArgument);
    EXPECT_FALSE(fixture.touched(node::kLineDebouncerTime));
}

/// @brief 时间戳字段不写设备，只由驱动侧换算使用。
TEST(HikvisionConfigMapping, TuningTimestampFieldsDoNotTouchDevice) {
    MappingFixture fixture;
    adapted::CameraTuning tuning;
    tuning.timestamp_source = adapted::TimestampSource::kDevice;
    tuning.device_to_host_offset_ns = std::optional<std::int64_t>(1000);

    ASSERT_TRUE(fixture.tune(tuning).ok());
    EXPECT_TRUE(fixture.api.snapshot_writes().empty());
}

/// @brief PTP 状态只在字符串恰为 `Slave` 时为真。
TEST(HikvisionConfigMapping, QueryPtpSlaveRequiresExactStatus) {
    test::MockMvsApi api;
    api.enum_values.emplace(std::string(node::kPtpStatus), "Slave");
    EXPECT_TRUE(detail::query_ptp_slave(api, nullptr));

    api.enum_values[std::string(node::kPtpStatus)] = "Master";
    EXPECT_FALSE(detail::query_ptp_slave(api, nullptr));
}

/// @brief PTP 节点不存在时不报错，只是视为非 Slave。
TEST(HikvisionConfigMapping, QueryPtpSlaveToleratesMissingNode) {
    test::MockMvsApi api;
    api.failing_nodes.emplace(std::string(node::kPtpStatus), adapted::mvs_error::kSupport);
    EXPECT_FALSE(detail::query_ptp_slave(api, nullptr));
}

/// @brief tick 频率读不到或非正数都归零，时间换算据此降级。
TEST(HikvisionConfigMapping, QueryTickFrequencyRejectsNonPositive) {
    test::MockMvsApi api;
    api.failing_nodes[std::string(node::kGevTimestampTickFrequency)] = adapted::mvs_error::kSupport;
    api.failing_nodes[std::string(node::kTimestampTickFrequency)] = adapted::mvs_error::kSupport;
    api.int_values[std::string(node::kDeviceTicksFrequency)] = 0;
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr), 0U);

    api.int_values[std::string(node::kDeviceTicksFrequency)] = -1;
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr), 0U);

    api.int_values[std::string(node::kDeviceTicksFrequency)] = 80'000'000;
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr), 80'000'000U);
}

TEST(HikvisionConfigMapping, TickFrequencyPrefersGigEThenGenericThenLegacy) {
    test::MockMvsApi api;
    api.int_values[std::string(node::kGevTimestampTickFrequency)] = 100'000'000;
    api.int_values[std::string(node::kTimestampTickFrequency)] = 90'000'000;
    api.int_values[std::string(node::kDeviceTicksFrequency)] = 80'000'000;
    detail::TickFrequencyDiagnostics report;
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr, &report), 100'000'000U);
    api.failing_nodes[std::string(node::kGevTimestampTickFrequency)] = adapted::mvs_error::kSupport;
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr, &report), 90'000'000U);
    api.failing_nodes[std::string(node::kTimestampTickFrequency)] = adapted::mvs_error::kSupport;
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr, &report), 80'000'000U);
    EXPECT_EQ(report.read_errors, 0U);
    EXPECT_EQ(report.invalid_values, 0U);
}

TEST(HikvisionConfigMapping, TickFrequencyFallsBackOnInvalidValues) {
    for (const std::int64_t value :
         {std::int64_t{0}, std::int64_t{-1},
          static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max()) + 1}) {
        test::MockMvsApi api;
        api.int_values[std::string(node::kGevTimestampTickFrequency)] = value;
        api.int_values[std::string(node::kTimestampTickFrequency)] = 80'000'000;
        detail::TickFrequencyDiagnostics report;
        EXPECT_EQ(detail::query_tick_frequency(api, nullptr, &report), 80'000'000U);
        EXPECT_EQ(report.invalid_values, 1U);
        EXPECT_EQ(report.read_errors, 0U);
    }
}

TEST(HikvisionConfigMapping, TickFrequencyAcceptsUint32UpperBound) {
    test::MockMvsApi api;
    api.int_values[std::string(node::kGevTimestampTickFrequency)] =
        std::numeric_limits<std::uint32_t>::max();
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr),
              std::numeric_limits<std::uint32_t>::max());
}

TEST(HikvisionConfigMapping, TickFrequencyRecordsErrorsEvenWhenFallbackSucceeds) {
    for (const auto code : {adapted::mvs_error::kAccessDenied, adapted::mvs_error::kBusy,
                            adapted::mvs_error::kGcTimeout}) {
        test::MockMvsApi api;
        api.failing_nodes[std::string(node::kGevTimestampTickFrequency)] = code;
        api.int_values[std::string(node::kTimestampTickFrequency)] = 80'000'000;
        detail::TickFrequencyDiagnostics report;
        EXPECT_EQ(detail::query_tick_frequency(api, nullptr, &report), 80'000'000U);
        EXPECT_EQ(report.read_errors, 1U);
        EXPECT_EQ(static_cast<std::uint32_t>(report.last_vendor_code), code);
    }
}

TEST(HikvisionConfigMapping, TickFrequencyAllUnsupportedIsNotAnSdkFailure) {
    test::MockMvsApi api;
    for (auto name : {node::kGevTimestampTickFrequency, node::kTimestampTickFrequency,
                      node::kDeviceTicksFrequency}) {
        api.failing_nodes[std::string(name)] = adapted::mvs_error::kSupport;
    }
    detail::TickFrequencyDiagnostics report{9, 9, 9};
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr, &report), 0U);
    EXPECT_EQ(report.read_errors, 0U);
    EXPECT_EQ(report.invalid_values, 0U);
    EXPECT_EQ(report.last_vendor_code, 0);
}

TEST(HikvisionConfigMapping, TickFrequencyAllReadFailuresRemainVisible) {
    test::MockMvsApi api;
    for (auto name : {node::kGevTimestampTickFrequency, node::kTimestampTickFrequency,
                      node::kDeviceTicksFrequency}) {
        api.failing_nodes[std::string(name)] = adapted::mvs_error::kGcTimeout;
    }
    detail::TickFrequencyDiagnostics report;
    EXPECT_EQ(detail::query_tick_frequency(api, nullptr, &report), 0U);
    EXPECT_EQ(report.read_errors, 3U);
    EXPECT_EQ(static_cast<std::uint32_t>(report.last_vendor_code), adapted::mvs_error::kGcTimeout);
}

} // namespace
} // namespace diesel::platform::driver::hikvision

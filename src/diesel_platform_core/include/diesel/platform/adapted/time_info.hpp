#pragma once

#include "diesel/platform/adapted/types.hpp"

namespace diesel::platform::adapted {

/**
 * @brief 帧内某个时间字段所属的时钟域。
 *
 * 供调用方判断该时间戳能否用于跨进程、跨机时间对齐（契约 §6.3）。
 * 各值的含义：
 * - `kSteady`：主机单调时钟（`std::chrono::steady_clock`），只适合测间隔，
 *   永不进入 ROS `header`；
 * - `kDevice`：设备时间轴，单调但无绝对纪元，仅可同设备内比较；
 * - `kPtp` / `kGpsPps`：已对齐到绝对纪元的设备时间，可直接当作 Unix 纪元时间；
 * - `kHostReceive`：主机收到该帧的时刻，**不是**设备时间（见 `make_time_info`）；
 * - `kUnknown`：未知域，调用方不得据此做任何跨源对齐。
 */
enum class TimeDomain { kUnknown, kSteady, kDevice, kPtp, kGpsPps, kHostReceive };

/**
 * @brief 帧内各时间字段的时钟域自述（契约 §6.3，Issue #17 §五 验收 #3 的载体）。
 *
 * 由 `sync` 推导，见 `make_time_info()`。
 */
struct TimeInfo {
    TimeDomain stamp_domain = TimeDomain::kUnknown; ///< `stamp` 的时钟域。
    TimeDomain receive_stamp_domain =
        TimeDomain::kSteady;                      ///< `receive_stamp` 的时钟域，恒为 `kSteady`。
    TimestampSync sync = TimestampSync::kUnknown; ///< 本帧同步状态，原样来自设备。
    bool stamp_is_absolute_epoch = false;         ///< `stamp` 是否可直接当作 Unix 纪元时间。
};

/**
 * @brief 由 `sync` 推出 `TimeInfo` 的其余三个字段（契约 §6.3 逐值映射）。
 *
 * | `sync` | `stamp_domain` | `stamp_is_absolute_epoch` |
 * |---|---|---|
 * | `kPtp` | `kPtp` | true |
 * | `kGpsPps` | `kGpsPps` | true |
 * | `kHostReceive` | `kHostReceive` | false |
 * | `kDeviceCalibrated` / `kPps` / `kNoSync` | `kDevice` | false |
 * | `kUnknown` | `kUnknown` | false |
 *
 * `receive_stamp_domain` 恒为 `kSteady`：`receive_stamp` 来自
 * `std::chrono::steady_clock`，不得与 `stamp` 相减，也不得进入 ROS `header`。
 *
 * `kHostReceive` 单列：这类帧的 `stamp` 是**主机收到该帧的时刻**，不是设备侧时间，
 * 故归 `kHostReceive` 域而不是 `kDevice`——归入 `kDevice` 会诱使调用方把主机时刻
 * 当设备时刻做跨机对齐。`kPps` 不同：PPS 边沿来自设备侧，`stamp` 仍在设备时间轴上，
 * 只是没有绝对纪元，故归 `kDevice`。
 *
 * `sync` 一律原样透传，不推断、不升级。
 *
 * @param sync 设备给出的同步状态。
 * @return 对应的时钟域自述。
 */
constexpr TimeInfo make_time_info(TimestampSync sync) noexcept {
    TimeInfo info;
    info.sync = sync;
    info.receive_stamp_domain = TimeDomain::kSteady;
    switch (sync) {
    case TimestampSync::kPtp:
        info.stamp_domain = TimeDomain::kPtp;
        info.stamp_is_absolute_epoch = true;
        break;
    case TimestampSync::kGpsPps:
        info.stamp_domain = TimeDomain::kGpsPps;
        info.stamp_is_absolute_epoch = true;
        break;
    case TimestampSync::kHostReceive:
        info.stamp_domain = TimeDomain::kHostReceive;
        info.stamp_is_absolute_epoch = false;
        break;
    case TimestampSync::kDeviceCalibrated:
    case TimestampSync::kPps:
    case TimestampSync::kNoSync:
        info.stamp_domain = TimeDomain::kDevice;
        info.stamp_is_absolute_epoch = false;
        break;
    case TimestampSync::kUnknown:
    default:
        info.stamp_domain = TimeDomain::kUnknown;
        info.stamp_is_absolute_epoch = false;
        break;
    }
    return info;
}

} // namespace diesel::platform::adapted
#include <gtest/gtest.h>

#include <array>
#include <type_traits>

#include "diesel/platform/adapted/time_info.hpp"
#include "diesel/platform/adapted/types.hpp"

namespace diesel::platform::adapted {
namespace {

using Sync = TimestampSync;

/**
 * @brief 契约 §6.3：`stamp_domain` 逐值映射（7 条，一条一 `sync` 值）。
 *
 * 这里把整张表钉死：改任何一格都会让对应 `sync` 的用例立刻变红。
 */
TEST(TimeInfoTest, StampDomainFollowsSync) {
    EXPECT_EQ(make_time_info(Sync::kPtp).stamp_domain, TimeDomain::kPtp);
    EXPECT_EQ(make_time_info(Sync::kGpsPps).stamp_domain, TimeDomain::kGpsPps);
    EXPECT_EQ(make_time_info(Sync::kHostReceive).stamp_domain, TimeDomain::kHostReceive);
    EXPECT_EQ(make_time_info(Sync::kDeviceCalibrated).stamp_domain, TimeDomain::kDevice);
    EXPECT_EQ(make_time_info(Sync::kPps).stamp_domain, TimeDomain::kDevice);
    EXPECT_EQ(make_time_info(Sync::kNoSync).stamp_domain, TimeDomain::kDevice);
    EXPECT_EQ(make_time_info(Sync::kUnknown).stamp_domain, TimeDomain::kUnknown);
}

/**
 * @brief `kHostReceive` 的 `stamp` 是主机接收时刻，不是设备时间，**不得**归入 `kDevice`。
 *
 * 归入 `kDevice` 会把主机时刻伪装成设备时间，诱使调用方做跨机对齐。
 */
TEST(TimeInfoTest, HostReceiveStampNeverEntersDeviceDomain) {
    const TimeInfo info = make_time_info(Sync::kHostReceive);

    EXPECT_EQ(info.stamp_domain, TimeDomain::kHostReceive);
    EXPECT_NE(info.stamp_domain, TimeDomain::kDevice);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
}

/**
 * @brief `kPps` 相反：PPS 边沿来自设备侧，`stamp` 仍在设备时间轴上，只是没有绝对纪元。
 */
TEST(TimeInfoTest, PpsStampStaysInDeviceDomainWithoutAbsoluteEpoch) {
    const TimeInfo info = make_time_info(Sync::kPps);

    EXPECT_EQ(info.stamp_domain, TimeDomain::kDevice);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
}

/// @brief 契约 §6.3：`stamp_is_absolute_epoch` 仅对 `kPtp` / `kGpsPps` 为 true。
TEST(TimeInfoTest, PtpAndGpsPpsStampsAreAbsoluteEpoch) {
    EXPECT_TRUE(make_time_info(Sync::kPtp).stamp_is_absolute_epoch);
    EXPECT_TRUE(make_time_info(Sync::kGpsPps).stamp_is_absolute_epoch);
}

/// @brief 其余全部 `sync` 的 `stamp_is_absolute_epoch` 必须为 false（无同步帧 stamp 为零）。
TEST(TimeInfoTest, OtherSyncsAreNotAbsoluteEpoch) {
    EXPECT_FALSE(make_time_info(Sync::kHostReceive).stamp_is_absolute_epoch);
    EXPECT_FALSE(make_time_info(Sync::kDeviceCalibrated).stamp_is_absolute_epoch);
    EXPECT_FALSE(make_time_info(Sync::kPps).stamp_is_absolute_epoch);
    EXPECT_FALSE(make_time_info(Sync::kNoSync).stamp_is_absolute_epoch);
    EXPECT_FALSE(make_time_info(Sync::kUnknown).stamp_is_absolute_epoch);
}

/**
 * @brief 契约 §6.3：`receive_stamp_domain` 恒为 `kSteady`——它来自 steady_clock，
 * 与 `stamp` 不同域，不得相减，也不得进入 ROS header。
 */
TEST(TimeInfoTest, ReceiveStampDomainIsAlwaysSteady) {
    constexpr std::array<Sync, 7> kAllSyncs = {
        Sync::kUnknown, Sync::kNoSync, Sync::kHostReceive, Sync::kDeviceCalibrated,
        Sync::kPps,     Sync::kPtp,    Sync::kGpsPps,
    };
    for (const Sync sync : kAllSyncs) {
        EXPECT_EQ(make_time_info(sync).receive_stamp_domain, TimeDomain::kSteady);
    }
}

/// @brief `sync` 原样透传，不推断、不升级：输出里的 `sync` 必须等于输入。
TEST(TimeInfoTest, SyncIsPassedThroughUnchanged) {
    constexpr std::array<Sync, 7> kAllSyncs = {
        Sync::kUnknown, Sync::kNoSync, Sync::kHostReceive, Sync::kDeviceCalibrated,
        Sync::kPps,     Sync::kPtp,    Sync::kGpsPps,
    };
    for (const Sync sync : kAllSyncs) {
        EXPECT_EQ(make_time_info(sync).sync, sync);
    }
}

/// @brief 默认构造与契约 §6.3「未读到帧」行一致：`{kUnknown, kSteady, kUnknown, false}`。
TEST(TimeInfoTest, DefaultMatchesUnreadFrameRow) {
    const TimeInfo info;

    EXPECT_EQ(info.stamp_domain, TimeDomain::kUnknown);
    EXPECT_EQ(info.receive_stamp_domain, TimeDomain::kSteady);
    EXPECT_EQ(info.sync, Sync::kUnknown);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
    EXPECT_EQ(make_time_info(Sync::kUnknown).stamp_domain, info.stamp_domain);
    EXPECT_EQ(make_time_info(Sync::kUnknown).receive_stamp_domain, info.receive_stamp_domain);
    EXPECT_EQ(make_time_info(Sync::kUnknown).sync, info.sync);
    EXPECT_EQ(make_time_info(Sync::kUnknown).stamp_is_absolute_epoch, info.stamp_is_absolute_epoch);
}

/// @brief `make_time_info` 是 `constexpr` 纯函数，可在编译期求值（Exchange 侧常量表会用到）。
TEST(TimeInfoTest, MakeTimeInfoIsConstexpr) {
    static_assert(make_time_info(Sync::kPtp).stamp_domain == TimeDomain::kPtp);
    static_assert(make_time_info(Sync::kHostReceive).stamp_domain == TimeDomain::kHostReceive);
    static_assert(make_time_info(Sync::kNoSync).stamp_is_absolute_epoch == false);
    static_assert(noexcept(make_time_info(Sync::kUnknown)));
}

} // namespace
} // namespace diesel::platform::adapted
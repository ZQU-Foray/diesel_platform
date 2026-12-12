#include <gtest/gtest.h>

#include <cstdint>
#include <memory>

#include "diesel/platform/adapted/time_info.hpp"
#include "diesel/platform/exchange/ipc.hpp"
#include "fake_device.hpp"

namespace diesel::platform::exchange {
namespace {

const time::Duration kReadTimeout = time::Duration::from_milliseconds(1);

/// @brief 非零样本时间戳：证明「绝对」判定不依赖 stamp 是否为零。
constexpr std::int64_t kStampNanoseconds = 1'764'000'000'123'456'789;

adapted::ImageFrame make_frame(adapted::TimestampSync sync) {
    adapted::ImageFrame frame;
    frame.width = 8;
    frame.height = 8;
    frame.stride = 8;
    frame.pixel_format = adapted::PixelFormat::kMono8;
    frame.sequence = 77;
    frame.stamp = time::Timestamp::from_nanoseconds(kStampNanoseconds);
    frame.receive_stamp = time::Timestamp::from_nanoseconds(kStampNanoseconds + 31);
    frame.device_time_ns = 1'234;
    frame.device_tick_frequency_hz = 1'000'000'000U;
    frame.sync = sync;
    return frame;
}

/// @brief 构造相机 + ipc Source，读入一帧带指定 sync 的帧，返回该 Source。
std::unique_ptr<Source<adapted::ImageFrame>>
source_after_frame(const std::shared_ptr<test::FakeCamera>& camera, adapted::TimestampSync sync) {
    auto source = make_source(camera);
    EXPECT_TRUE(source.ok()) << (source.ok() ? "" : source.error().message);
    EXPECT_TRUE(camera->inject_stamped_frame(1, make_frame(sync)));
    adapted::FrameLease<adapted::ImageFrame> lease;
    EXPECT_TRUE(source.ok() && source.value()->read(lease, kReadTimeout).ok());
    EXPECT_TRUE(static_cast<bool>(lease));
    return source.ok() ? std::move(source.value()) : nullptr;
}

std::shared_ptr<test::FakeCamera> open_camera() {
    auto camera = std::make_shared<test::FakeCamera>();
    EXPECT_TRUE(camera->open().ok());
    EXPECT_TRUE(camera->start().ok());
    return camera;
}

/// @brief §6.3 未读到帧行：{kUnknown, kSteady, kUnknown, false}，不抛不阻塞。
TEST(TimeInfoTest, UnreadSourceReturnsDefaultTimeInfo) {
    auto camera = open_camera();
    auto source = make_source(camera);
    ASSERT_TRUE(source.ok()) << source.error().message;

    const adapted::TimeInfo info = source.value()->time_info();
    EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kUnknown);
    EXPECT_EQ(info.receive_stamp_domain, adapted::TimeDomain::kSteady);
    EXPECT_EQ(info.sync, adapted::TimestampSync::kUnknown);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
}

/// @brief 读超时（未拿到帧）不算「读到帧」：time_info 仍保持默认值。
TEST(TimeInfoTest, TimedOutReadKeepsDefaultTimeInfo) {
    auto camera = open_camera();
    auto source = make_source(camera);
    ASSERT_TRUE(source.ok()) << source.error().message;

    adapted::FrameLease<adapted::ImageFrame> lease;
    const Result<void> read = source.value()->read(lease, kReadTimeout);
    ASSERT_FALSE(read.ok());
    EXPECT_EQ(read.error().code, ErrorCode::kTimeout);

    const adapted::TimeInfo info = source.value()->time_info();
    EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kUnknown);
    EXPECT_EQ(info.sync, adapted::TimestampSync::kUnknown);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
}

/// @brief §6.3 第 1 行：kPtp → stamp_domain kPtp 且 stamp_is_absolute_epoch=true。
TEST(TimeInfoTest, PtpStampIsAbsoluteEpoch) {
    auto camera = open_camera();
    auto source = source_after_frame(camera, adapted::TimestampSync::kPtp);
    ASSERT_TRUE(source != nullptr);

    const adapted::TimeInfo info = source->time_info();
    EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kPtp);
    EXPECT_EQ(info.sync, adapted::TimestampSync::kPtp);
    EXPECT_TRUE(info.stamp_is_absolute_epoch);
}

/// @brief §6.3 第 1 行：kGpsPps → stamp_domain kGpsPps 且绝对。
TEST(TimeInfoTest, GpsPpsStampIsGpsPpsDomainAndAbsolute) {
    auto camera = open_camera();
    auto source = source_after_frame(camera, adapted::TimestampSync::kGpsPps);
    ASSERT_TRUE(source != nullptr);

    const adapted::TimeInfo info = source->time_info();
    EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kGpsPps);
    EXPECT_EQ(info.sync, adapted::TimestampSync::kGpsPps);
    EXPECT_TRUE(info.stamp_is_absolute_epoch);
}

/// @brief §6.3：kHostReceive 单列，不得归入 kDevice（主机时刻不是设备时刻）。
TEST(TimeInfoTest, HostReceiveStampOwnsHostReceiveDomain) {
    auto camera = open_camera();
    auto source = source_after_frame(camera, adapted::TimestampSync::kHostReceive);
    ASSERT_TRUE(source != nullptr);

    const adapted::TimeInfo info = source->time_info();
    EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kHostReceive);
    EXPECT_NE(info.stamp_domain, adapted::TimeDomain::kDevice);
    EXPECT_EQ(info.sync, adapted::TimestampSync::kHostReceive);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
}

/// @brief §6.3 第 1 行：kDeviceCalibrated / kPps / kNoSync → kDevice，且不绝对。
TEST(TimeInfoTest, DeviceRelativeSyncsMapToDeviceDomainWithoutAbsoluteEpoch) {
    const adapted::TimestampSync relative_syncs[] = {adapted::TimestampSync::kDeviceCalibrated,
                                                     adapted::TimestampSync::kPps,
                                                     adapted::TimestampSync::kNoSync};
    for (const adapted::TimestampSync sync : relative_syncs) {
        auto camera = open_camera();
        auto source = source_after_frame(camera, sync);
        ASSERT_TRUE(source != nullptr) << "sync=" << static_cast<int>(sync);

        const adapted::TimeInfo info = source->time_info();
        EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kDevice)
            << "sync=" << static_cast<int>(sync);
        EXPECT_EQ(info.sync, sync) << "sync must be passed through unchanged";
        EXPECT_FALSE(info.stamp_is_absolute_epoch) << "sync=" << static_cast<int>(sync);
    }
}

/// @brief §6.3 第 2 行：receive_stamp_domain 恒 kSteady，与 sync 无关。
TEST(TimeInfoTest, SteadyReceiveStampNeverEntersHeader) {
    const adapted::TimestampSync all_syncs[] = {
        adapted::TimestampSync::kUnknown,     adapted::TimestampSync::kNoSync,
        adapted::TimestampSync::kHostReceive, adapted::TimestampSync::kDeviceCalibrated,
        adapted::TimestampSync::kPps,         adapted::TimestampSync::kPtp,
        adapted::TimestampSync::kGpsPps};
    for (const adapted::TimestampSync sync : all_syncs) {
        const adapted::TimeInfo info = adapted::make_time_info(sync);
        EXPECT_EQ(info.receive_stamp_domain, adapted::TimeDomain::kSteady)
            << "sync=" << static_cast<int>(sync);
    }
}

/// @brief §6.3 第 4 行：只有 kPtp / kGpsPps 为绝对纪元，其余一律 false。
TEST(TimeInfoTest, OnlyPtpAndGpsPpsAreAbsoluteEpoch) {
    EXPECT_TRUE(adapted::make_time_info(adapted::TimestampSync::kPtp).stamp_is_absolute_epoch);
    EXPECT_TRUE(adapted::make_time_info(adapted::TimestampSync::kGpsPps).stamp_is_absolute_epoch);
    const adapted::TimestampSync non_absolute[] = {
        adapted::TimestampSync::kUnknown, adapted::TimestampSync::kNoSync,
        adapted::TimestampSync::kHostReceive, adapted::TimestampSync::kDeviceCalibrated,
        adapted::TimestampSync::kPps};
    for (const adapted::TimestampSync sync : non_absolute) {
        EXPECT_FALSE(adapted::make_time_info(sync).stamp_is_absolute_epoch)
            << "sync=" << static_cast<int>(sync);
    }
}

/// @brief 连续两帧：time_info 跟随最近一次成功 read 的帧，而不是第一帧。
TEST(TimeInfoTest, TimeInfoFollowsMostRecentFrame) {
    auto camera = open_camera();
    auto source = source_after_frame(camera, adapted::TimestampSync::kPtp);
    ASSERT_TRUE(source != nullptr);
    ASSERT_EQ(source->time_info().sync, adapted::TimestampSync::kPtp);

    ASSERT_TRUE(camera->inject_stamped_frame(2, make_frame(adapted::TimestampSync::kNoSync)));
    adapted::FrameLease<adapted::ImageFrame> lease;
    ASSERT_TRUE(source->read(lease, kReadTimeout).ok());
    ASSERT_TRUE(static_cast<bool>(lease));

    const adapted::TimeInfo info = source->time_info();
    EXPECT_EQ(info.sync, adapted::TimestampSync::kNoSync);
    EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kDevice);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
    // read() 语义不变：帧本身仍带原始未同步的 stamp 与 sync。
    EXPECT_EQ(lease->sync, adapted::TimestampSync::kNoSync);
    EXPECT_EQ(lease->stamp.nanoseconds_since_epoch(), kStampNanoseconds);
}

/// @brief 点云 Source 同样实现 time_info（基类纯虚对两种帧一视同仁）。
TEST(TimeInfoTest, PointCloudSourceReportsTimeInfo) {
    auto lidar = std::make_shared<test::FakeLidar>();
    ASSERT_TRUE(lidar->open().ok());
    ASSERT_TRUE(lidar->start().ok());
    auto source = make_source(lidar);
    ASSERT_TRUE(source.ok()) << source.error().message;
    EXPECT_EQ(source.value()->time_info().stamp_domain, adapted::TimeDomain::kUnknown);

    ASSERT_TRUE(lidar->inject_cloud(9));
    adapted::FrameLease<adapted::PointCloudFrame> lease;
    ASSERT_TRUE(source.value()->read(lease, kReadTimeout).ok());
    ASSERT_TRUE(static_cast<bool>(lease));
    // FakeLidar 的帧是未同步（kNoSync）时间轴。
    const adapted::TimeInfo info = source.value()->time_info();
    EXPECT_EQ(info.sync, lease->sync);
    EXPECT_EQ(info.receive_stamp_domain, adapted::TimeDomain::kSteady);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
}

} // namespace
} // namespace diesel::platform::exchange
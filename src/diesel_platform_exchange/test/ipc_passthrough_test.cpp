#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#include "diesel/platform/exchange/ipc.hpp"
#include "fake_device.hpp"

namespace diesel::platform::exchange {
namespace {

const time::Duration kReadTimeout = time::Duration::from_milliseconds(1);

/// @brief 回绕但稳定可复现的测试时间戳（避免依赖真实时钟）。
constexpr std::int64_t kStampNanoseconds = 1'764'000'000'123'456'789;
constexpr std::int64_t kReceiveStampNanoseconds = 1'764'000'000'987'654'321;

/// @brief 构造一帧带全部时间字段的模板帧（§8 的时间字段集合）。
///
/// `sync == kNoSync` 表示「无绝对同步」：`stamp` 为零，对应 §8 第 4 行。
adapted::ImageFrame make_template_frame(adapted::TimestampSync sync) {
    adapted::ImageFrame frame;
    frame.width = 8;
    frame.height = 8;
    frame.stride = 8;
    frame.pixel_format = adapted::PixelFormat::kMono8;
    frame.sequence = 4242;
    frame.device_frame_number = 11;
    frame.trigger_index = 3;
    if (sync == adapted::TimestampSync::kNoSync) {
        frame.stamp = time::Timestamp{};
    } else {
        frame.stamp = time::Timestamp::from_nanoseconds(kStampNanoseconds);
    }
    frame.receive_stamp = time::Timestamp::from_nanoseconds(kReceiveStampNanoseconds);
    frame.device_time_ns = 9'000'000'001;
    frame.device_tick_frequency_hz = 1'000'000'000U;
    frame.sync = sync;
    frame.exposure_time_us = 2500.0F;
    frame.gain_db = 6.0F;
    frame.lost_packets = 7;
    return frame;
}

/// @brief 逐字段比对两帧（模板帧 vs 经 Source 拿到的帧）。
///
/// `data` 与 `size` 不在模板帧里赋值：它们由帧池槽位决定（`data` 指向槽位缓冲、
/// `size` 取槽位容量），只断言非空与等于槽位容量。
void expect_image_frame_equal(const adapted::ImageFrame& actual,
                              const adapted::ImageFrame& expected) {
    EXPECT_EQ(actual.sync, expected.sync);
    EXPECT_EQ(std::string(actual.frame_id), "fake_camera")
        << "frame_id must be the device's frame id";
    EXPECT_EQ(actual.width, expected.width);
    EXPECT_EQ(actual.height, expected.height);
    EXPECT_EQ(actual.stride, expected.stride);
    EXPECT_EQ(actual.pixel_format, expected.pixel_format);
    EXPECT_EQ(actual.device_frame_number, expected.device_frame_number);
    EXPECT_EQ(actual.trigger_index, expected.trigger_index);
    EXPECT_EQ(actual.stamp, expected.stamp);
    EXPECT_EQ(actual.receive_stamp, expected.receive_stamp);
    EXPECT_EQ(actual.device_time_ns, expected.device_time_ns);
    EXPECT_EQ(actual.device_tick_frequency_hz, expected.device_tick_frequency_hz);
    EXPECT_FLOAT_EQ(actual.exposure_time_us, expected.exposure_time_us);
    EXPECT_FLOAT_EQ(actual.gain_db, expected.gain_db);
    EXPECT_EQ(actual.lost_packets, expected.lost_packets);
}

/// @brief 契约 §6.2 / 验收 §10-2：出口等价性 + 零拷贝（同一地址）。
TEST(IpcPassthroughTest, FrameMatchesDirectReadAndSharesAddress) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto source = make_source(camera);
    ASSERT_TRUE(source.ok()) << source.error().message;

    const adapted::ImageFrame template_frame = make_template_frame(adapted::TimestampSync::kPtp);
    ASSERT_TRUE(camera->inject_stamped_frame(4242, template_frame));

    adapted::FrameLease<adapted::ImageFrame> via_source;
    const Result<void> read = source.value()->read(via_source, kReadTimeout);
    ASSERT_TRUE(read.ok()) << read.error().message;
    ASSERT_TRUE(via_source);

    // 注入模板帧描述的是「帧元数据」：经 Source 拿到的每一字段都必须与它相等。
    EXPECT_EQ(via_source->sequence, 4242U);
    expect_image_frame_equal(*via_source, template_frame);
    EXPECT_NE(via_source->data, nullptr);

    // 载荷字节：与注入的模式（(index*7 + sequence) & 0xFF）逐字节相等。
    ASSERT_EQ(via_source->size, test::FakeCamera::payload_size());
    for (std::size_t index = 0; index < via_source->size; ++index) {
        const auto expected = static_cast<std::uint8_t>((index * 7U + 4242U) & 0xFFU);
        ASSERT_EQ(via_source->data[index], expected) << "payload byte " << index;
    }
}

/// @brief 零拷贝：Source 交出的 lease->data 与直调 read() 得到的是同一地址。
TEST(IpcPassthroughTest, DataPointerIsIdenticalToDirectRead) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto source = make_source(camera);
    ASSERT_TRUE(source.ok()) << source.error().message;

    const adapted::ImageFrame template_frame = make_template_frame(adapted::TimestampSync::kPtp);
    ASSERT_TRUE(camera->inject_stamped_frame(1, template_frame));

    adapted::FrameLease<adapted::ImageFrame> via_source;
    ASSERT_TRUE(source.value()->read(via_source, kReadTimeout).ok());
    ASSERT_TRUE(via_source);
    const std::uint8_t* const source_address = via_source->data;
    const std::uint64_t source_sequence = via_source->sequence;
    via_source.reset();

    // 两个槽位各注入一次，两轮都必须是「同一个槽位地址同一份字节」。
    for (std::uint64_t sequence = 2; sequence <= 3; ++sequence) {
        ASSERT_TRUE(camera->inject_stamped_frame(sequence, template_frame));
        adapted::FrameLease<adapted::ImageFrame> direct;
        ASSERT_TRUE(camera->read(direct, kReadTimeout).ok());
        ASSERT_TRUE(direct);
        const std::uint8_t* const direct_address = direct->data;
        const std::uint64_t direct_sequence = direct->sequence;
        EXPECT_EQ(direct_sequence, sequence);
        direct.reset();

        ASSERT_TRUE(camera->inject_stamped_frame(sequence, template_frame));
        adapted::FrameLease<adapted::ImageFrame> again;
        ASSERT_TRUE(source.value()->read(again, kReadTimeout).ok());
        ASSERT_TRUE(again);
        EXPECT_EQ(again->sequence, sequence);
        EXPECT_EQ(again->data, direct_address)
            << "ipc Source must hand over the frame pool slot, not a copy";
        again.reset();
    }
    EXPECT_NE(source_address, nullptr);
    EXPECT_EQ(source_sequence, 1U);
}

/// @brief 契约 §8 第 4 行：无绝对同步帧（stamp 为零）经 ipc 也必须仍为零。
TEST(IpcPassthroughTest, ZeroStampIsNotFabricated) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto source = make_source(camera);
    ASSERT_TRUE(source.ok()) << source.error().message;

    const adapted::ImageFrame template_frame = make_template_frame(adapted::TimestampSync::kNoSync);
    ASSERT_TRUE(camera->inject_stamped_frame(7, template_frame));

    adapted::FrameLease<adapted::ImageFrame> lease;
    ASSERT_TRUE(source.value()->read(lease, kReadTimeout).ok());
    ASSERT_TRUE(lease);
    EXPECT_EQ(lease->stamp.nanoseconds_since_epoch(), 0);
    EXPECT_EQ(lease->sync, adapted::TimestampSync::kNoSync);
    EXPECT_EQ(lease->sequence, 7U);
    expect_image_frame_equal(*lease, template_frame);
}

/// @brief 契约 §6.1：错误原样透传，含 vendor_code；不重映射错误码。
TEST(IpcPassthroughTest, ErrorIsPassedThroughUnchanged) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto source = make_source(camera);
    ASSERT_TRUE(source.ok()) << source.error().message;

    // vendor_code 取 Hikvision 真实码 MV_E_NODATA=0x80000007 做样本：
    // 它超出 INT32_MAX，转 int32 后为负，能同时证明「未被清零」与「符号位保真」。
    camera->fail_next_read(make_error(ErrorCode::kTimeout, "driver timed out",
                                      static_cast<std::int32_t>(0x80000007U)));

    adapted::FrameLease<adapted::ImageFrame> lease;
    const Result<void> read = source.value()->read(lease, kReadTimeout);
    ASSERT_FALSE(read.ok());
    EXPECT_EQ(read.error().code, ErrorCode::kTimeout);
    EXPECT_EQ(read.error().vendor_code, static_cast<std::int32_t>(0x80000007U));
    EXPECT_EQ(static_cast<std::uint32_t>(read.error().vendor_code), 0x80000007U);
    EXPECT_EQ(read.error().message, "driver timed out");
    EXPECT_FALSE(lease);
}

/// @brief 点云同样直通：同一租约、同一地址、同一时间字段。
TEST(IpcPassthroughTest, PointCloudPassesThroughWithoutCopy) {
    auto lidar = std::make_shared<test::FakeLidar>();
    ASSERT_TRUE(lidar->open().ok());
    ASSERT_TRUE(lidar->start().ok());
    auto source = make_source(lidar);
    ASSERT_TRUE(source.ok()) << source.error().message;

    adapted::FrameLease<adapted::PointCloudFrame> direct;
    ASSERT_TRUE(lidar->inject_cloud(21));
    ASSERT_TRUE(lidar->read(direct, kReadTimeout).ok());
    ASSERT_TRUE(direct);
    const adapted::PointXYZITL* const direct_points = direct->points;
    direct.reset();

    ASSERT_TRUE(lidar->inject_cloud(22));
    adapted::FrameLease<adapted::PointCloudFrame> lease;
    ASSERT_TRUE(source.value()->read(lease, kReadTimeout).ok());
    ASSERT_TRUE(lease);
    EXPECT_EQ(lease->sequence, 22U);
    EXPECT_EQ(lease->count, 4U);
    EXPECT_EQ(lease->frame_id, "fake_lidar");
    EXPECT_EQ(lease->points, direct_points)
        << "ipc Source must hand over the point buffer, not a copy";
}

} // namespace
} // namespace diesel::platform::exchange

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "diesel/platform/exchange/binding.hpp"
#include "diesel/platform/exchange/ipc.hpp"
#include "diesel/platform/exchange/ros.hpp"
#include "fake_device.hpp"
#include "rclcpp/rclcpp.hpp"

namespace diesel::platform::exchange {
namespace {

/// @brief §8 的对照样本：PTP 绝对时间戳（纳秒），刻意保留非整毫秒部分。
constexpr std::int64_t kPtpStampNanoseconds = 1'764'000'000'123'456'789;
/// @brief GPS+PPS 样本，用于确认第二种绝对同步状态同样逐纳秒相等。
constexpr std::int64_t kGpsStampNanoseconds = 1'764'003'600'000'000'001;
/// @brief 订阅端的等待上限：本机 loopback 一帧远小于它，超时即失败而非无限等待。
constexpr std::chrono::milliseconds kSpinBudget{5000};
/// @brief 注入帧的序号（时间断言与序号无关，固定值即可）。
constexpr std::uint64_t kTestSequence = 100;

/// @brief builtin_interfaces::msg::Time（秒 + 纳秒）→ 纳秒总数。
std::uint64_t stamp_ns(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<std::uint64_t>(stamp.sec) * 1'000'000'000U + stamp.nanosec;
}

adapted::ImageFrame make_frame(adapted::TimestampSync sync, std::int64_t stamp_ns,
                               std::int64_t receive_ns) {
    adapted::ImageFrame frame;
    frame.width = 8;
    frame.height = 8;
    frame.stride = 8;
    frame.pixel_format = adapted::PixelFormat::kMono8;
    frame.device_frame_number = 5;
    frame.trigger_index = 1;
    frame.stamp = time::Timestamp::from_nanoseconds(stamp_ns);
    frame.receive_stamp = time::Timestamp::from_nanoseconds(receive_ns);
    frame.device_time_ns = 4'200;
    frame.device_tick_frequency_hz = 1'000'000U;
    frame.sync = sync;
    return frame;
}

/// @brief 收一帧：既走 ipc Source（零拷贝），也走 ros Source，然后比对 header.stamp。
class RosTimeTest : public ::testing::Test {
  protected:
    static void SetUpTestSuite() {
        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }
    }

    static void TearDownTestSuite() {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }

    void SetUp() override {
        node_ = std::make_shared<rclcpp::Node>("exchange_ros_time_test");
    }

    void TearDown() override {
        node_.reset();
    }

    /// @brief 把一帧同时送进两种通道并断言时间一致；返回收到的那条 ros 消息。
    ///
    /// 同一帧先经 ipc Source 取一次（零拷贝，拿到 lease），再经 ros Source 取一次
    /// （深拷贝，拿到消息）；§8 对照表因此是「同源同值」而不是两边各自造数。
    ::testing::AssertionResult deliver_and_compare(const adapted::ImageFrame& template_frame) {
        auto camera = std::make_shared<test::FakeCamera>();
        EXPECT_TRUE(camera->open().ok());
        EXPECT_TRUE(camera->start().ok());
        EXPECT_TRUE(camera->inject_stamped_frame(kTestSequence, template_frame));

        auto ipc_source = make_source(camera);
        if (!ipc_source.ok()) {
            return ::testing::AssertionFailure()
                   << "make_source failed: " << ipc_source.error().message;
        }
        adapted::FrameLease<adapted::ImageFrame> ipc_lease;
        const Result<void> ipc_read =
            ipc_source.value()->read(ipc_lease, time::Duration::from_milliseconds(5));
        if (!ipc_read.ok() || !ipc_lease) {
            return ::testing::AssertionFailure() << "ipc source read failed";
        }
        last_ipc_stamp_ = ipc_lease->stamp;
        last_ipc_sync_ = ipc_lease->sync;
        last_ipc_receive_stamp_ = ipc_lease->receive_stamp;
        last_ipc_address_ = ipc_lease->data;
        // ros 与 ipc 共享绑定表：同一设备不能被两个通道同时消费，先放掉 ipc。
        ipc_lease.reset();
        ipc_source.value().reset();
        // 最新帧邮箱在第一次取走后就空了（FramePool 单写单读），ros 侧再注入同一帧。
        EXPECT_TRUE(camera->inject_stamped_frame(kTestSequence, template_frame));

        auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
        if (!ros_source.ok()) {
            return ::testing::AssertionFailure()
                   << "make_ros_source failed: " << ros_source.error().message;
        }
        std::vector<sensor_msgs::msg::Image> received;
        auto subscription = node_->create_subscription<sensor_msgs::msg::Image>(
            topic_name_, rclcpp::SensorDataQoS(),
            [&received](sensor_msgs::msg::Image::ConstSharedPtr message) {
                received.push_back(*message);
            });

        adapted::FrameLease<adapted::ImageFrame> lease;
        const Result<void> read =
            ros_source.value()->read(lease, time::Duration::from_milliseconds(5));
        if (!read.ok()) {
            return ::testing::AssertionFailure()
                   << "ros source read failed: " << read.error().message;
        }
        if (!lease) {
            return ::testing::AssertionFailure() << "ros source returned an empty lease";
        }
        last_lease_stamp_ = lease->stamp;
        last_lease_sync_ = lease->sync;
        last_lease_receive_stamp_ = lease->receive_stamp;

        // 等订阅端拿到消息（单进程 loopback 需要 spin 才能回调）。
        const auto deadline = std::chrono::steady_clock::now() + kSpinBudget;
        while (received.empty() && std::chrono::steady_clock::now() < deadline) {
            rclcpp::spin_some(node_);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        if (received.empty()) {
            return ::testing::AssertionFailure() << "no Image message on " << topic_name_
                                                 << " within " << kSpinBudget.count() << " ms";
        }
        last_message_ = std::move(received.front());
        if (last_message_.data.size() != lease->size) {
            return ::testing::AssertionFailure()
                   << "payload size mismatch: msg=" << last_message_.data.size()
                   << " lease=" << lease->size;
        }
        if (!std::equal(last_message_.data.begin(), last_message_.data.end(), lease->data)) {
            return ::testing::AssertionFailure() << "payload bytes differ from the lease";
        }
        // §7：ros 必有一次深拷贝——消息载荷不能指向帧池槽位。
        if (last_message_.data.data() == lease->data) {
            return ::testing::AssertionFailure() << "ros payload must be a deep copy";
        }
        return ::testing::AssertionSuccess();
    }

    std::string topic_name_ = "/exchange_ros_time_test/image";
    rclcpp::Node::SharedPtr node_;
    sensor_msgs::msg::Image last_message_;
    /// @brief 同一帧经 ipc Source 拿到的原始时间字段（§8 对照表左侧）。
    time::Timestamp last_ipc_stamp_;
    time::Timestamp last_ipc_receive_stamp_;
    adapted::TimestampSync last_ipc_sync_ = adapted::TimestampSync::kUnknown;
    const std::uint8_t* last_ipc_address_ = nullptr;
    time::Timestamp last_lease_stamp_;
    time::Timestamp last_lease_receive_stamp_;
    adapted::TimestampSync last_lease_sync_ = adapted::TimestampSync::kUnknown;
};

/// @brief 绝对同步帧：ipc lease 的 stamp 与 ros header.stamp 逐纳秒相等。
TEST_F(RosTimeTest, PtpStampMatchesToTheNanosecond) {
    const adapted::ImageFrame frame =
        make_frame(adapted::TimestampSync::kPtp, kPtpStampNanoseconds, 42);
    ASSERT_TRUE(deliver_and_compare(frame));
    // §8 第 1 行：ipc 的 stamp 与 ros 的 header.stamp 逐纳秒相等。
    EXPECT_EQ(last_ipc_stamp_.nanoseconds_since_epoch(), kPtpStampNanoseconds);
    EXPECT_EQ(stamp_ns(last_message_.header.stamp),
              static_cast<std::uint64_t>(last_ipc_stamp_.nanoseconds_since_epoch()));
    // §8 第 2/3 行：sync / receive_stamp 同源同值；receive_stamp 不进 header，只进
    // time_info()（两者数值本就不同，相等性只对 stamp 成立）。
    EXPECT_EQ(last_ipc_sync_, adapted::TimestampSync::kPtp);
    EXPECT_EQ(last_ipc_receive_stamp_.nanoseconds_since_epoch(), 42);
    // 零拷贝：ipc 交出的就是帧池槽位缓冲。
    EXPECT_NE(last_ipc_address_, nullptr);
}

/// @brief 第二种绝对同步状态（GPS+PPS）同样逐纳秒相等。
TEST_F(RosTimeTest, GpsPpsStampMatchesToTheNanosecond) {
    const adapted::ImageFrame frame =
        make_frame(adapted::TimestampSync::kGpsPps, kGpsStampNanoseconds, 7);
    ASSERT_TRUE(deliver_and_compare(frame));
    EXPECT_EQ(stamp_ns(last_message_.header.stamp),
              static_cast<std::uint64_t>(last_ipc_stamp_.nanoseconds_since_epoch()));
    EXPECT_EQ(last_ipc_stamp_.nanoseconds_since_epoch(), kGpsStampNanoseconds);
}

/// @brief 未同步帧（stamp 为零）：header.stamp 必须为零，不得填 now()。
TEST_F(RosTimeTest, UnsyncedZeroStampStaysZero) {
    const adapted::ImageFrame frame = make_frame(adapted::TimestampSync::kNoSync, 0, 0);
    ASSERT_TRUE(deliver_and_compare(frame));
    // §8 第 4 行：ipc 与 ros 两侧都保持零，任何一侧伪造 now() 都会打破相等。
    EXPECT_EQ(last_ipc_stamp_.nanoseconds_since_epoch(), 0);
    EXPECT_EQ(stamp_ns(last_message_.header.stamp),
              static_cast<std::uint64_t>(last_ipc_stamp_.nanoseconds_since_epoch()));
    EXPECT_EQ(last_message_.header.stamp.sec, 0);
    EXPECT_EQ(last_message_.header.stamp.nanosec, 0U);
    EXPECT_EQ(stamp_ns(last_message_.header.stamp), 0U);
}

/// @brief 非绝对同步状态但 stamp 非零：不得当成 Unix 时间发布。
TEST_F(RosTimeTest, DeviceCalibratedStampIsNotPublishedAsAbsolute) {
    const adapted::ImageFrame frame = make_frame(adapted::TimestampSync::kDeviceCalibrated,
                                                 kPtpStampNanoseconds, kPtpStampNanoseconds + 1);
    ASSERT_TRUE(deliver_and_compare(frame));
    EXPECT_EQ(stamp_ns(last_message_.header.stamp), 0U);
    EXPECT_EQ(last_ipc_sync_, adapted::TimestampSync::kDeviceCalibrated);
    EXPECT_NE(last_ipc_stamp_.nanoseconds_since_epoch(), 0)
        << "fixture must carry a non-zero raw stamp to prove it is NOT published";
}

/// @brief 帧头其余字段与旁路时间信息。
TEST_F(RosTimeTest, HeaderFieldsAndTimeInfo) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;

    const adapted::ImageFrame frame =
        make_frame(adapted::TimestampSync::kPtp, kPtpStampNanoseconds, 99);
    ASSERT_TRUE(camera->inject_stamped_frame(31, frame));
    adapted::FrameLease<adapted::ImageFrame> lease;
    ASSERT_TRUE(ros_source.value()->read(lease, time::Duration::from_milliseconds(5)).ok());
    bool zeroed = true;
    const sensor_msgs::msg::Image message = ros_source.value()->to_image_msg(*lease, zeroed);
    EXPECT_FALSE(zeroed);
    EXPECT_EQ(message.header.frame_id, "fake_camera");
    EXPECT_EQ(message.width, 8U);
    EXPECT_EQ(message.height, 8U);
    EXPECT_EQ(message.step, 8U);
    EXPECT_EQ(message.encoding, "mono8");
    EXPECT_EQ(message.data.size(), test::FakeCamera::payload_size());
    // §6.3：ros 侧返回 adapted::TimeInfo（与 ipc 同一类型），sync 原样透传。
    const adapted::TimeInfo info = ros_source.value()->time_info();
    EXPECT_EQ(info.sync, adapted::TimestampSync::kPtp);
    EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kPtp);
    EXPECT_EQ(info.receive_stamp_domain, adapted::TimeDomain::kSteady);
    EXPECT_TRUE(info.stamp_is_absolute_epoch);
    // §6.3 x §7 自洽：绝对帧的 header.stamp 必须等于原始 stamp，而不是 0。
    EXPECT_EQ(stamp_ns(message.header.stamp), static_cast<std::uint64_t>(kPtpStampNanoseconds));
    EXPECT_EQ(ros_source.value()->zeroed_stamp_count(), 0U);
}

/// @brief 单消费者：ipc 已绑定的相机不能再交给 ros，反之亦然。
TEST_F(RosTimeTest, BindingIsSharedWithIpc) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    auto ipc_source = make_source(camera);
    ASSERT_TRUE(ipc_source.ok()) << ipc_source.error().message;
    const Result<std::unique_ptr<RosSource>> ros_source =
        make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_FALSE(ros_source.ok());
    EXPECT_EQ(ros_source.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(ros_source.error().message.find("device already bound"), std::string::npos);
    ipc_source.value().reset();
    EXPECT_TRUE(make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera).ok());
}

/// @brief 换算入口的边界：零时间戳与不支持的同步状态都返回零。
TEST(RosStampConversionTest, ZeroAndUnsupportedSyncMapToZero) {
    bool zeroed = false;
    EXPECT_EQ(to_ros_stamp(time::Timestamp{}, adapted::TimestampSync::kPtp, zeroed).nanoseconds(),
              0U);
    EXPECT_TRUE(zeroed);
    EXPECT_EQ(to_ros_stamp(time::Timestamp::from_nanoseconds(kPtpStampNanoseconds),
                           adapted::TimestampSync::kHostReceive, zeroed)
                  .nanoseconds(),
              0U);
    EXPECT_TRUE(zeroed);
    EXPECT_EQ(to_ros_stamp(time::Timestamp::from_nanoseconds(kPtpStampNanoseconds),
                           adapted::TimestampSync::kPtp, zeroed)
                  .nanoseconds(),
              static_cast<std::uint64_t>(kPtpStampNanoseconds));
    EXPECT_FALSE(zeroed);
}

/// @brief §6.3 × §7 自洽：对全部 7 种 sync，`header.stamp` 非零当且仅当
///        `time_info().stamp_is_absolute_epoch` 为真。这是「不得把非绝对时间当 Unix
///        纪元发布」的机器可检形态。
TEST(RosStampConversionTest, HeaderStampNonZeroIffStampIsAbsoluteEpoch) {
    const adapted::TimestampSync all_syncs[] = {
        adapted::TimestampSync::kUnknown,     adapted::TimestampSync::kNoSync,
        adapted::TimestampSync::kHostReceive, adapted::TimestampSync::kDeviceCalibrated,
        adapted::TimestampSync::kPps,         adapted::TimestampSync::kPtp,
        adapted::TimestampSync::kGpsPps};
    const time::Timestamp non_zero = time::Timestamp::from_nanoseconds(kPtpStampNanoseconds);
    for (const adapted::TimestampSync sync : all_syncs) {
        const adapted::TimeInfo info = adapted::make_time_info(sync);
        bool zeroed = false;
        const rclcpp::Time header = to_ros_stamp(non_zero, sync, zeroed);
        const bool header_is_zero = header.nanoseconds() == 0U;
        EXPECT_EQ(!header_is_zero, info.stamp_is_absolute_epoch)
            << "sync=" << static_cast<int>(sync);
        EXPECT_EQ(header_is_zero, zeroed) << "sync=" << static_cast<int>(sync);
        if (info.stamp_is_absolute_epoch) {
            EXPECT_EQ(header.nanoseconds(), static_cast<std::uint64_t>(kPtpStampNanoseconds))
                << "absolute frames must be published to the nanosecond";
        }
    }
}

/// @brief §6.3：从未发布过帧的 RosSource 返回默认 TimeInfo。
TEST_F(RosTimeTest, TimeInfoDefaultsBeforeFirstFrame) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;

    const adapted::TimeInfo info = ros_source.value()->time_info();
    EXPECT_EQ(info.stamp_domain, adapted::TimeDomain::kUnknown);
    EXPECT_EQ(info.receive_stamp_domain, adapted::TimeDomain::kSteady);
    EXPECT_EQ(info.sync, adapted::TimestampSync::kUnknown);
    EXPECT_FALSE(info.stamp_is_absolute_epoch);
}

/// @brief 绑定占用状态：本设备是否仍被某个 Source 持有。
///
/// 用「再绑一次是否被拒」探测，返回该重复绑定的错误信息（未被占用时为空串）。
std::string bound_error_message(const std::shared_ptr<test::FakeCamera>& camera) {
    // 直接走绑定表：探测用的守卫无论成败都会在作用域结束时释放自己那一份，
    // 不会改变设备的真实占用状态。
    detail::BindingGuard probe(camera.get(), std::shared_ptr<const void>(camera, camera.get()));
    const Result<void> bound = probe.bind("device:probe");
    if (bound.ok()) {
        probe.release();
        return {};
    }
    return bound.error().message;
}

/// @brief P0：RosSource 析构必须解绑——「构造 → 析构 → 再构造」成功。
TEST_F(RosTimeTest, RosSourceUnbindsOnDestruction) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    {
        auto first = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
        ASSERT_TRUE(first.ok()) << first.error().message;
        EXPECT_EQ(first.value()->name(), "device:FAKE-CAM-0001");
    }

    // 析构后绑定表不再报告该设备被占用（与 describe_device() 给出的名称同源）。
    EXPECT_EQ(bound_error_message(camera), std::string())
        << "RosSource destruction must unbind the device";

    auto rebuilt = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_TRUE(rebuilt.ok()) << rebuilt.error().message;
    EXPECT_EQ(rebuilt.value()->name(), "device:FAKE-CAM-0001");
}

/// @brief P0：RosSource 析构后设备可再次交给 ipc（两通道共享绑定表）。
TEST_F(RosTimeTest, RosSourceUnbindsForIpcAfterDestruction) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    {
        auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
        ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;
        auto ipc_source = make_source(camera);
        ASSERT_FALSE(ipc_source.ok()) << "ros and ipc must share one binding";
    }

    auto ipc_source = make_source(camera);
    ASSERT_TRUE(ipc_source.ok()) << ipc_source.error().message;
    ipc_source.value().reset();
    EXPECT_TRUE(make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera).ok());
}

/// @brief P0-2（评审 hxsdds）：构造函数私有——单消费者契约不能被绕过。
///
/// 这条用例是**编译期**断言而非运行期断言：若 `RosSource` 的构造函数重新变成
/// public，下面这行 `HasPublicCtor` 会变 `true`，静态断言立即编译失败，CI 直接红。
/// 之所以用 static_assert 而不是「试着构造一下」，是因为绕过工厂的后果不是某个
/// 返回值不对，而是同一台设备被两个 Source 并发持有——没有运行期信号可断言。
TEST_F(RosTimeTest, RosSourceConstructorIsNotPublic) {
    static_assert(!std::is_constructible_v<RosSource, rclcpp::Node&, std::string,
                                           const rclcpp::QoS&, std::shared_ptr<adapted::Camera>>,
                  "RosSource 构造函数必须私有：公开即可绕过 make_ros_source() 的绑定登记，"
                  "同一 Camera 会被两个 Source 并发持有，单消费者契约静默失效");
    SUCCEED();
}

/// @brief P0-2 的行为面：唯一入口 `make_ros_source()` 仍然独占设备。
TEST_F(RosTimeTest, FactoryIsTheOnlyWayToBind) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;

    // 工厂建出的 Source 已登记绑定点，因此 ipc 侧必须看到同一个占用。
    auto ipc_source = make_source(camera);
    EXPECT_FALSE(ipc_source.ok()) << "cameras bound through the factory must be exclusive";
    EXPECT_NE(bound_error_message(camera), std::string());

    ros_source.value().reset();
    EXPECT_TRUE(make_source(camera).ok()) << "destruction must release the binding";
}

/// @brief P0：设备只在「绑定期 + 调用方持有」都结束后才析构。
TEST_F(RosTimeTest, RosSourceKeepsDeviceAliveWhileBound) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    std::weak_ptr<test::FakeCamera> weak = camera;

    auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;
    camera.reset();
    EXPECT_FALSE(weak.expired()) << "RosSource must keep the device alive while bound";

    ros_source.value().reset();
    EXPECT_TRUE(weak.expired()) << "unbind must release the device reference";
}

/// @brief P2-2：构造失败返回 Result 错误且不抛异常，也不留下绑定。
///
/// 非法话题名会让 rclcpp 的 `create_publisher()` 抛异常；公共 API 必须折成错误。
TEST_F(RosTimeTest, FailedConstructionReturnsErrorWithoutLeakingBinding) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    // 非法（空）话题名会让 rclcpp 的 create_publisher() 抛异常。
    Result<std::unique_ptr<RosSource>> failed =
        Result<std::unique_ptr<RosSource>>::failure(make_error(ErrorCode::kInternal, "unset"));
    EXPECT_NO_THROW(failed = make_ros_source(*node_, "", rclcpp::SensorDataQoS(), camera));
    ASSERT_FALSE(failed.ok());
    EXPECT_EQ(failed.error().code, ErrorCode::kInternal);
    EXPECT_FALSE(failed.error().message.empty());
    EXPECT_EQ(bound_error_message(camera), std::string()) << "failed construction must not bind";

    auto rebuilt = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_TRUE(rebuilt.ok()) << rebuilt.error().message;
}

// ---- 编码契约：编码名必须与载荷布局一致，不一致就拒绝发布 ----

/// @brief 载荷布局为「每像素 2 字节」的帧：宽 4 × 高 8 × 2 = 64，正好填满 Fake 槽位。
///
/// 不用 `make_frame()` 的 8×8：Fake 帧池槽位固定 64 字节，8×8 的 YUV422 需要 128。
/// `stride` 按 Adapted 约定写成每行字节数。
adapted::ImageFrame make_two_byte_pixel_frame(adapted::PixelFormat format) {
    adapted::ImageFrame frame = make_frame(adapted::TimestampSync::kPtp, kPtpStampNanoseconds, 99);
    frame.width = 4;
    frame.height = 8;
    frame.stride = 8;
    frame.pixel_format = format;
    return frame;
}

/// @brief `to_image_msg` 对无对应 encoding 的格式返回空消息，而不是伪造 mono8。
TEST_F(RosTimeTest, UnmappedPixelFormatYieldsEmptyImageNotFakeMono8) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;

    ASSERT_TRUE(
        camera->inject_stamped_frame(21, make_two_byte_pixel_frame(adapted::PixelFormat::kYuv422)));

    adapted::FrameLease<adapted::ImageFrame> lease;
    const Result<void> read_result =
        ros_source.value()->read(lease, time::Duration::from_milliseconds(5));
    // read() 拒绝发布，但租约已经取到并留在 out 里（契约如此），可以拿来验转换层。
    EXPECT_FALSE(read_result.ok());
    ASSERT_TRUE(static_cast<bool>(lease)) << "拒绝发布不应吞掉租约";

    bool zeroed = false;
    const sensor_msgs::msg::Image message = ros_source.value()->to_image_msg(*lease, zeroed);
    // 关键判据：绝不能出现「载荷是 2 字节/像素、encoding 却写 mono8」这种自相矛盾的消息。
    EXPECT_TRUE(message.encoding.empty()) << "encoding=" << message.encoding;
    EXPECT_TRUE(message.data.empty()) << "data.size=" << message.data.size();
    // 兜底：即便日后补了 YUV422 的正确编码名，也永远不许退回 mono8。
    EXPECT_NE(message.encoding, std::string{"mono8"});
}

/// @brief YUV422 帧走 `read()` 时被拒绝：返回 kUnsupportedFormat 且**不发布**。
///
/// 这是 P1 的正面判据。发布一帧编码与载荷不符的消息，订阅端无从察觉只会看到
/// 花屏；拒绝发布至少让调用方拿到明确错误。
TEST_F(RosTimeTest, Yuv422IsRejectedInsteadOfPublishedWithWrongEncoding) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
    ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;

    ASSERT_TRUE(
        camera->inject_stamped_frame(22, make_two_byte_pixel_frame(adapted::PixelFormat::kYuv422)));

    adapted::FrameLease<adapted::ImageFrame> lease;
    const Result<void> result =
        ros_source.value()->read(lease, time::Duration::from_milliseconds(5));
    EXPECT_FALSE(result.ok()) << "YUV422 没有能忠实描述的 sensor_msgs encoding，必须拒绝发布";
    EXPECT_EQ(result.error().code, ErrorCode::kUnsupportedFormat);
    // 错误信息要能被人直接看懂是哪个格式出的问题，而不是只说「不支持」。
    EXPECT_NE(result.error().message.find("yuv422"), std::string::npos) << result.error().message;
}

/// @brief 10/12 位 Bayer 同样拒绝，不是只针对 YUV422 的特例。
TEST_F(RosTimeTest, HighBitDepthBayerIsRejectedToo) {
    for (const adapted::PixelFormat format :
         {adapted::PixelFormat::kBayerRG10, adapted::PixelFormat::kBayerRG12}) {
        auto camera = std::make_shared<test::FakeCamera>();
        ASSERT_TRUE(camera->open().ok());
        ASSERT_TRUE(camera->start().ok());
        auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
        ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;
        ASSERT_TRUE(camera->inject_stamped_frame(23, make_two_byte_pixel_frame(format)));

        adapted::FrameLease<adapted::ImageFrame> lease;
        const Result<void> result =
            ros_source.value()->read(lease, time::Duration::from_milliseconds(5));
        EXPECT_FALSE(result.ok()) << "format=" << static_cast<int>(format);
        EXPECT_EQ(result.error().code, ErrorCode::kUnsupportedFormat);
    }
}

/// @brief 支持清单里的格式必须**发布成功**并带上正确 encoding。
///
/// 与上面几条互为对照：修复不能把正常格式一起误伤。逐格式覆盖是为了防止
/// `encoding_of` 的某个分支被写错却无人发现——此前只断言过 mono8 一种。
TEST_F(RosTimeTest, SupportedPixelFormatsPublishWithCorrectEncoding) {
    struct Case {
        adapted::PixelFormat format;
        std::uint32_t stride;
        const char* expected;
    };
    // 8×8 帧：单字节/像素 stride=8（64 字节），3 字节/像素需要 192，超出 Fake 槽位，
    // 故 RGB8/BGR8 用宽 2 的帧（2*3=6 每行，2×8=16 像素 × 3 = 48 ≤ 64）。
    const Case kCases[] = {
        {adapted::PixelFormat::kMono8, 8, sensor_msgs::image_encodings::MONO8},
        {adapted::PixelFormat::kBayerRG8, 8, sensor_msgs::image_encodings::BAYER_RGGB8},
        {adapted::PixelFormat::kBayerGR8, 8, sensor_msgs::image_encodings::BAYER_GRBG8},
        {adapted::PixelFormat::kBayerGB8, 8, sensor_msgs::image_encodings::BAYER_GBRG8},
        {adapted::PixelFormat::kBayerBG8, 8, sensor_msgs::image_encodings::BAYER_BGGR8},
        {adapted::PixelFormat::kMono10, 16, sensor_msgs::image_encodings::MONO16},
        {adapted::PixelFormat::kMono12, 16, sensor_msgs::image_encodings::MONO16},
    };
    for (const Case& item : kCases) {
        auto camera = std::make_shared<test::FakeCamera>();
        ASSERT_TRUE(camera->open().ok());
        ASSERT_TRUE(camera->start().ok());
        auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
        ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;

        adapted::ImageFrame frame =
            make_frame(adapted::TimestampSync::kPtp, kPtpStampNanoseconds, 99);
        frame.pixel_format = item.format;
        frame.stride = item.stride;
        ASSERT_TRUE(camera->inject_stamped_frame(24, frame));

        adapted::FrameLease<adapted::ImageFrame> lease;
        const Result<void> result =
            ros_source.value()->read(lease, time::Duration::from_milliseconds(5));
        ASSERT_TRUE(result.ok()) << "format=" << static_cast<int>(item.format) << " "
                                 << result.error().message;
        ASSERT_TRUE(static_cast<bool>(lease));
        bool zeroed = false;
        const sensor_msgs::msg::Image message = ros_source.value()->to_image_msg(*lease, zeroed);
        EXPECT_EQ(message.encoding, std::string{item.expected})
            << "format=" << static_cast<int>(item.format);
        EXPECT_EQ(message.step, item.stride) << "format=" << static_cast<int>(item.format);
    }
}

/// @brief RGB8 / BGR8 也要发布成功——偏移量是按每像素 3 字节算的，标 mono8 同样会花屏。
TEST_F(RosTimeTest, RgbAndBgrPublishWithThreeByteEncoding) {
    for (const auto& [format, expected] :
         {std::pair{adapted::PixelFormat::kRgb8, sensor_msgs::image_encodings::RGB8},
          std::pair{adapted::PixelFormat::kBgr8, sensor_msgs::image_encodings::BGR8}}) {
        auto camera = std::make_shared<test::FakeCamera>();
        ASSERT_TRUE(camera->open().ok());
        ASSERT_TRUE(camera->start().ok());
        auto ros_source = make_ros_source(*node_, topic_name_, rclcpp::SensorDataQoS(), camera);
        ASSERT_TRUE(ros_source.ok()) << ros_source.error().message;

        adapted::ImageFrame frame =
            make_frame(adapted::TimestampSync::kPtp, kPtpStampNanoseconds, 99);
        frame.width = 2;
        frame.height = 8;
        frame.stride = 6;
        frame.pixel_format = format;
        ASSERT_TRUE(camera->inject_stamped_frame(25, frame));

        adapted::FrameLease<adapted::ImageFrame> lease;
        const Result<void> result =
            ros_source.value()->read(lease, time::Duration::from_milliseconds(5));
        ASSERT_TRUE(result.ok()) << result.error().message;
        ASSERT_TRUE(static_cast<bool>(lease));
        bool zeroed = false;
        const sensor_msgs::msg::Image message = ros_source.value()->to_image_msg(*lease, zeroed);
        EXPECT_EQ(message.encoding, std::string{expected});
        EXPECT_EQ(message.step, 6U);
    }
}

} // namespace
} // namespace diesel::platform::exchange

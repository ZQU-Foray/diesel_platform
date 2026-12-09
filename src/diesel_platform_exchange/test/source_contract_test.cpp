#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "diesel/platform/exchange/ipc.hpp"
#include "fake_device.hpp"

namespace diesel::platform::exchange {
namespace {

/// @brief 契约 §6.1：同一 Device 上的第二个 Source 必须显式失败。
TEST(SourceContractTest, SecondSourceOnSameCameraIsRejected) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    auto first = make_source(camera);
    ASSERT_TRUE(first.ok()) << first.error().message;

    auto second = make_source(camera);
    ASSERT_FALSE(second.ok());
    EXPECT_EQ(second.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(second.error().message.find("device already bound"), std::string::npos)
        << second.error().message;
}

/// @brief 契约 §6.1：第一个 Source 析构后解绑，同一 Device 可再次构造。
TEST(SourceContractTest, CameraSourceCanBeRebuiltAfterDestruction) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());

    {
        auto first = make_source(camera);
        ASSERT_TRUE(first.ok()) << first.error().message;
        EXPECT_FALSE(make_source(camera).ok());
    }

    auto rebuilt = make_source(camera);
    ASSERT_TRUE(rebuilt.ok()) << rebuilt.error().message;
    EXPECT_EQ(rebuilt.value()->name(), "device:FAKE-CAM-0001");
}

/// @brief 契约 §6.1：雷达同样一 Device 一 Source，析构后可重新构造。
TEST(SourceContractTest, SecondSourceOnSameLidarIsRejectedAndUnbinds) {
    auto lidar = std::make_shared<test::FakeLidar>();
    ASSERT_TRUE(lidar->open().ok());
    ASSERT_TRUE(lidar->start().ok());

    {
        auto first = make_source(lidar);
        ASSERT_TRUE(first.ok()) << first.error().message;

        auto second = make_source(lidar);
        ASSERT_FALSE(second.ok());
        EXPECT_EQ(second.error().code, ErrorCode::kInvalidArgument);
        EXPECT_NE(second.error().message.find(kDeviceAlreadyBoundMessage), std::string::npos)
            << second.error().message;
    }

    auto rebuilt = make_source(lidar);
    ASSERT_TRUE(rebuilt.ok()) << rebuilt.error().message;
}

/// @brief 绑定表以 Device 为键：两个不同 Device 各自可有 Source。
TEST(SourceContractTest, DistinctDevicesBindIndependently) {
    auto first_camera = std::make_shared<test::FakeCamera>();
    auto second_camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(first_camera->open().ok());
    ASSERT_TRUE(first_camera->start().ok());
    ASSERT_TRUE(second_camera->open().ok());
    ASSERT_TRUE(second_camera->start().ok());

    auto first = make_source(first_camera);
    auto second = make_source(second_camera);
    ASSERT_TRUE(first.ok()) << first.error().message;
    ASSERT_TRUE(second.ok()) << second.error().message;
}

/// @brief 空指针不是「已被绑定」：返回 kInvalidArgument 且不占用绑定表。
TEST(SourceContractTest, NullDeviceIsInvalidArgument) {
    auto null_camera = make_source(std::shared_ptr<adapted::Camera>());
    ASSERT_FALSE(null_camera.ok());
    EXPECT_EQ(null_camera.error().code, ErrorCode::kInvalidArgument);

    auto null_lidar = make_source(std::shared_ptr<adapted::Lidar>());
    ASSERT_FALSE(null_lidar.ok());
    EXPECT_EQ(null_lidar.error().code, ErrorCode::kInvalidArgument);
}

/// @brief Source 在绑定期内持有设备强引用：调用方提前释放 shared_ptr 不影响读取。
TEST(SourceContractTest, SourceKeepsDeviceAlive) {
    auto camera = std::make_shared<test::FakeCamera>();
    ASSERT_TRUE(camera->open().ok());
    ASSERT_TRUE(camera->start().ok());
    std::weak_ptr<test::FakeCamera> weak = camera;

    auto source = make_source(camera);
    ASSERT_TRUE(source.ok()) << source.error().message;
    camera.reset();
    EXPECT_FALSE(weak.expired()) << "Source must keep the device alive while bound";

    source.value().reset();
    EXPECT_TRUE(weak.expired()) << "unbind must release the device reference";
}

} // namespace
} // namespace diesel::platform::exchange

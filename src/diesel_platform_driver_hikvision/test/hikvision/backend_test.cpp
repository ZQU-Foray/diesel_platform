#include <gtest/gtest.h>

#include <memory>

#include "diesel/platform/driver/hikvision/camera.hpp"

namespace diesel::platform::driver::hikvision {
namespace {

adapted::CameraConfig make_config() {
    adapted::CameraConfig config;
    config.selector.serial = "DB0985207";
    config.width = 720;
    config.height = 540;
    return config;
}

#if DIESEL_DRIVER_HIKVISION_HAS_SDK
/**
 * @brief 启用 SDK 时只验证「能构造」，**不** open。
 *
 * 单测机器上没有相机、也不该依赖现场网络；真实取流由 HIL 脚本与
 * `diesel_hikvision_dump` 覆盖。
 */
TEST(HikvisionBackend, PublicFactoryConstructsWithSdk) {
    auto camera = make_camera(make_config());

    ASSERT_TRUE(camera.ok()) << camera.error().message;
    ASSERT_NE(camera.value(), nullptr);
    EXPECT_EQ(camera.value()->state(), adapted::DeviceState::kClosed);
}
#else
/**
 * @brief 未启用 SDK 时后端是 stub：构造成功但 open() 报 `kSdkUnavailable`。
 *
 * 这样上层配置/状态机可以照常构建与加载，失败点集中在设备访问处。
 */
TEST(HikvisionBackend, PublicFactoryReportsSdkUnavailable) {
    auto camera = make_camera(make_config());

    ASSERT_TRUE(camera.ok()) << camera.error().message;
    const auto status = camera.value()->open();
    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkUnavailable);
}
#endif

} // namespace
} // namespace diesel::platform::driver::hikvision

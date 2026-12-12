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
 * @brief 未启用 SDK 时 GigE 后端是 stub：构造成功但 open() 报 `kSdkUnavailable`。
 *
 * 原生 USB3 后端编进来后，默认 `Transport::kAny` 会先枚举 USB3：没有 USB3
 * 相机时返回空列表，`CameraImpl` 报 `kDeviceNotFound`——这是更准确的“没找到
 * 相机”，不再是“MVS SDK 未启用”。因此这里把传输固定为 `kGigE`，专门钉住
 * stub 的契约，而不是放宽断言去接受任意错误码。
 *
 * 这样上层配置/状态机可以照常构建与加载，失败点集中在设备访问处。
 */
TEST(HikvisionBackend, PublicFactoryReportsSdkUnavailable) {
    auto config = make_config();
#if DIESEL_HIKVISION_HAS_NATIVE_USB3
    config.selector.transport = adapted::Transport::kGigE;
#endif
    auto camera = make_camera(config);

    ASSERT_TRUE(camera.ok()) << camera.error().message;
    const auto status = camera.value()->open();
    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkUnavailable);
}
#endif

} // namespace
} // namespace diesel::platform::driver::hikvision

#include <gtest/gtest.h>

#include <memory>

#include "diesel/platform/driver/hikvision/camera.hpp"
#include "hikvision/mvs_api.hpp"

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

namespace detail {

/// 被测函数在 camera_public_factory.cpp，测试只依赖公开的 Result 语义。
Result<std::vector<DeviceDescriptor>>
merge_any_enumerations(Result<std::vector<DeviceDescriptor>> usb3,
                       Result<std::vector<DeviceDescriptor>> gige);

namespace {

Result<std::vector<DeviceDescriptor>> no_devices() {
    return Result<std::vector<DeviceDescriptor>>::success(std::vector<DeviceDescriptor>{});
}

Result<std::vector<DeviceDescriptor>> one_device() {
    DeviceDescriptor device;
    device.transport = adapted::Transport::kUsb3;
    device.serial = "USB3-TEST";
    return Result<std::vector<DeviceDescriptor>>::success(std::vector<DeviceDescriptor>{device});
}

TEST(HikvisionAnyEnumeration, KeepsUsb3ErrorWhenGigeHasNoDevices) {
    auto merged = merge_any_enumerations(Result<std::vector<DeviceDescriptor>>::failure(make_error(
                                             ErrorCode::kPermissionDenied, "USB3 无权限访问设备")),
                                         no_devices());
    ASSERT_FALSE(merged.ok());
    EXPECT_EQ(merged.error().code, ErrorCode::kPermissionDenied);
    EXPECT_NE(merged.error().message.find("USB3"), std::string::npos);
    EXPECT_NE(merged.error().message.find("无权限"), std::string::npos);
    EXPECT_NE(merged.error().message.find("GigE"), std::string::npos);
}

TEST(HikvisionAnyEnumeration, BothEmptyIsDeviceNotFound) {
    auto merged = merge_any_enumerations(no_devices(), no_devices());
    ASSERT_FALSE(merged.ok());
    EXPECT_EQ(merged.error().code, ErrorCode::kDeviceNotFound);
    EXPECT_NE(merged.error().message.find("USB3"), std::string::npos);
    EXPECT_NE(merged.error().message.find("GigE"), std::string::npos);
}

TEST(HikvisionAnyEnumeration, EmptyUsb3AndSdkUnavailableGigeIsDeviceNotFound) {
    auto merged = merge_any_enumerations(
        no_devices(), Result<std::vector<DeviceDescriptor>>::failure(
                          make_error(ErrorCode::kSdkUnavailable, "MVS SDK 未启用")));
    ASSERT_FALSE(merged.ok());
    EXPECT_EQ(merged.error().code, ErrorCode::kDeviceNotFound);
    EXPECT_NE(merged.error().message.find("MVS SDK 未启用"), std::string::npos);
}

TEST(HikvisionAnyEnumeration, KeepsDevicesWhenOtherSideFails) {
    auto merged = merge_any_enumerations(
        one_device(), Result<std::vector<DeviceDescriptor>>::failure(
                          make_error(ErrorCode::kSdkUnavailable, "MVS SDK 未启用")));
    ASSERT_TRUE(merged.ok()) << merged.error().message;
    ASSERT_EQ(merged.value().size(), 1U);
    EXPECT_EQ(merged.value().front().serial, "USB3-TEST");
}

} // namespace
} // namespace detail

#if DIESEL_HIKVISION_HAS_NATIVE_USB3 && !DIESEL_DRIVER_HIKVISION_HAS_SDK
/**
 * @brief `kAny` 在 USB3 为空（或 serial 不匹配）时不再退化成「MVS SDK 未启用」。
 *
 * 原测试把传输固定成 `kGigE` 钉住 stub 契约；这里补上 native 开启后的新语义：
 * 默认 `kAny` 会枚举 USB3，没有匹配相机时直接 `kDeviceNotFound`。用不存在的
 * serial 触发，避免单测真的打开现场相机。
 */
TEST(HikvisionBackend, PublicFactoryAnyReportsDeviceNotFound) {
    auto config = make_config();
    config.selector.transport = adapted::Transport::kAny;
    config.selector.serial = "NO-SUCH-SERIAL-0000";
    auto camera = make_camera(config);

    ASSERT_TRUE(camera.ok()) << camera.error().message;
    const auto status = camera.value()->open();
    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kDeviceNotFound);
}
#endif

} // namespace diesel::platform::driver::hikvision

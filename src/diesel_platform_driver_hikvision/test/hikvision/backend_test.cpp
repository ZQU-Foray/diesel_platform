#include <gtest/gtest.h>

#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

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

namespace {

DeviceDescriptor make_device(adapted::Transport transport, std::string serial) {
    DeviceDescriptor device;
    device.transport = transport;
    device.serial = std::move(serial);
    return device;
}

Result<std::vector<DeviceDescriptor>> devices_of(std::vector<DeviceDescriptor> devices) {
    return Result<std::vector<DeviceDescriptor>>::success(std::move(devices));
}

} // namespace

/**
 * @brief 两侧报同一个 serial（MVS 与原生后端都看得见同一台 USB3 相机）时并成一条。
 *
 * 不去重会让上层看到两台同 serial 的设备：`camera_up --list` 打两行，按 serial
 * 选择时行为取决于顺序，现场极易接错。保留先出现者（USB3 侧在前）。
 */
TEST(HikvisionAnyEnumeration, DedupsSameSerialKeepingUsb3First) {
    auto merged =
        merge_any_enumerations(devices_of({make_device(adapted::Transport::kUsb3, "DUP-SERIAL")}),
                               devices_of({make_device(adapted::Transport::kGigE, "DUP-SERIAL"),
                                           make_device(adapted::Transport::kGigE, "GIGE-ONLY")}));
    ASSERT_TRUE(merged.ok()) << merged.error().message;
    ASSERT_EQ(merged.value().size(), 2U);
    EXPECT_EQ(merged.value()[0].serial, "DUP-SERIAL");
    EXPECT_EQ(merged.value()[0].transport, adapted::Transport::kUsb3);
    EXPECT_EQ(merged.value()[1].serial, "GIGE-ONLY");
}

/// @brief serial 为空（读不到 iSerialNumber）时不参与去重，否则会误并不同相机。
TEST(HikvisionAnyEnumeration, KeepsEmptySerialsSeparately) {
    auto merged = merge_any_enumerations(devices_of({make_device(adapted::Transport::kUsb3, "")}),
                                         devices_of({make_device(adapted::Transport::kGigE, "")}));
    ASSERT_TRUE(merged.ok()) << merged.error().message;
    EXPECT_EQ(merged.value().size(), 2U);
}

#if DIESEL_HIKVISION_HAS_NATIVE_USB3
namespace {

/// @brief 假后端：只记录「被谁调用」，用来验证 kUsb3 的分派目标，不碰真 SDK/硬件。
class FakeMvsApi final : public MvsApi {
  public:
    explicit FakeMvsApi(std::string tag) : tag_(std::move(tag)) {
    }

    int enumerate_calls = 0;
    int create_calls = 0;

    const std::string& tag() const noexcept {
        return tag_;
    }

    Result<std::vector<DeviceDescriptor>> enumerate(adapted::Transport) override {
        ++enumerate_calls;
        return Result<std::vector<DeviceDescriptor>>::failure(
            make_error(ErrorCode::kDeviceNotFound, tag_ + " 侧没有设备"));
    }

    Result<void*> create_handle(const DeviceDescriptor&) override {
        ++create_calls;
        return Result<void*>::failure(make_error(ErrorCode::kSdkUnavailable, tag_ + " 侧没有 SDK"));
    }

    void destroy_handle(void*) noexcept override {
    }
    Result<void> open_device(void*) override {
        return Result<void>::success();
    }
    Result<void> close_device(void*) override {
        return Result<void>::success();
    }
    void register_exception(void*, ExceptionCallback, void*) override {
    }
    Result<void> set_int(void*, std::string_view, std::int64_t) override {
        return Result<void>::success();
    }
    Result<std::int64_t> get_int(void*, std::string_view) override {
        return Result<std::int64_t>::success(0);
    }
    Result<void> set_float(void*, std::string_view, double) override {
        return Result<void>::success();
    }
    Result<double> get_float(void*, std::string_view) override {
        return Result<double>::success(0.0);
    }
    Result<void> set_bool(void*, std::string_view, bool) override {
        return Result<void>::success();
    }
    Result<bool> get_bool(void*, std::string_view) override {
        return Result<bool>::success(false);
    }
    Result<void> set_enum_by_string(void*, std::string_view, std::string_view) override {
        return Result<void>::success();
    }
    Result<std::string> get_enum(void*, std::string_view) override {
        return Result<std::string>::success(std::string{});
    }
    Result<void> set_image_node_count(void*, std::uint32_t) override {
        return Result<void>::success();
    }
    Result<void> start_grabbing(void*) override {
        return Result<void>::success();
    }
    Result<void> stop_grabbing(void*) override {
        return Result<void>::success();
    }
    Result<std::unique_ptr<FrameView>> get_frame(void*, std::uint32_t) override {
        return Result<std::unique_ptr<FrameView>>::failure(
            make_error(ErrorCode::kNotSupported, "假后端不支持取帧"));
    }
    void free_frame(void*, std::unique_ptr<FrameView>) noexcept override {
    }
    Result<std::uint32_t> optimal_packet_size(void*) override {
        return Result<std::uint32_t>::success(0);
    }
    Result<void> trigger_software(void*) override {
        return Result<void>::success();
    }
    std::uint32_t sdk_version() const noexcept override {
        return 0;
    }

  private:
    std::string tag_;
};

/// @brief 设置/清除 `DIESEL_HIKVISION_USB3_BACKEND`，析构时恢复原值（测试互不影响）。
class ScopedUsb3BackendEnv {
  public:
    explicit ScopedUsb3BackendEnv(const char* value) {
        if (const char* old = std::getenv(kUsb3BackendEnvName)) {
            had_old_ = true;
            old_ = old;
        }
        if (value == nullptr) {
            ::unsetenv(kUsb3BackendEnvName);
        } else {
            ::setenv(kUsb3BackendEnvName, value, 1);
        }
    }

    ~ScopedUsb3BackendEnv() {
        if (had_old_) {
            ::setenv(kUsb3BackendEnvName, old_.c_str(), 1);
        } else {
            ::unsetenv(kUsb3BackendEnvName);
        }
    }

    ScopedUsb3BackendEnv(const ScopedUsb3BackendEnv&) = delete;
    ScopedUsb3BackendEnv& operator=(const ScopedUsb3BackendEnv&) = delete;

  private:
    static constexpr const char* kUsb3BackendEnvName = "DIESEL_HIKVISION_USB3_BACKEND";
    bool had_old_ = false;
    std::string old_;
};

} // namespace

/// @brief 默认（未设置环境变量）由原生后端接管 `kUsb3`。
TEST(HikvisionUsb3BackendSwitch, DefaultRoutesUsb3ToNative) {
    ScopedUsb3BackendEnv env(nullptr);
    ASSERT_FALSE(usb3_mvs_backend_requested());

    auto native = std::make_shared<FakeMvsApi>("native");
    auto fallback = std::make_shared<FakeMvsApi>("mvs");
    auto api = make_dispatch_mvs_api(native, fallback);

    const auto result = api->enumerate(adapted::Transport::kUsb3);
    ASSERT_FALSE(result.ok());
    EXPECT_NE(result.error().message.find("native"), std::string::npos);
    EXPECT_EQ(native->enumerate_calls, 1);
    EXPECT_EQ(fallback->enumerate_calls, 0);
}

/// @brief `=mvs` 时 USB3 交回 MVS，并在错误文案里说明是被环境变量切回。
TEST(HikvisionUsb3BackendSwitch, EnvMvsRoutesUsb3ToMvs) {
    ScopedUsb3BackendEnv env("mvs");
    ASSERT_TRUE(usb3_mvs_backend_requested());

    auto native = std::make_shared<FakeMvsApi>("native");
    auto fallback = std::make_shared<FakeMvsApi>("mvs");
    auto api = make_dispatch_mvs_api(native, fallback);

    const auto result = api->enumerate(adapted::Transport::kUsb3);
    ASSERT_FALSE(result.ok());
    EXPECT_NE(result.error().message.find("mvs 侧"), std::string::npos);
    EXPECT_NE(result.error().message.find("DIESEL_HIKVISION_USB3_BACKEND=mvs"), std::string::npos);
    EXPECT_EQ(native->enumerate_calls, 0);
    EXPECT_EQ(fallback->enumerate_calls, 1);
}

/// @brief `=mvs` 时 `kAny` 不再合并两侧，整体行为回到引入原生后端之前。
TEST(HikvisionUsb3BackendSwitch, EnvMvsSkipsAnyMerge) {
    ScopedUsb3BackendEnv env("mvs");

    auto native = std::make_shared<FakeMvsApi>("native");
    auto fallback = std::make_shared<FakeMvsApi>("mvs");
    auto api = make_dispatch_mvs_api(native, fallback);

    const auto result = api->enumerate(adapted::Transport::kAny);
    ASSERT_FALSE(result.ok());
    EXPECT_EQ(native->enumerate_calls, 0);
    EXPECT_EQ(fallback->enumerate_calls, 1);
}

/// @brief `=mvs` 时 open 路径（create_handle）也走 MVS，失败文案带切回说明。
TEST(HikvisionUsb3BackendSwitch, EnvMvsRoutesHandleCreationToMvs) {
    ScopedUsb3BackendEnv env("mvs");

    auto native = std::make_shared<FakeMvsApi>("native");
    auto fallback = std::make_shared<FakeMvsApi>("mvs");
    auto api = make_dispatch_mvs_api(native, fallback);

    const auto handle = api->create_handle(make_device(adapted::Transport::kUsb3, "USB3-1"));
    ASSERT_FALSE(handle.ok());
    EXPECT_EQ(handle.error().code, ErrorCode::kSdkUnavailable);
    EXPECT_NE(handle.error().message.find("DIESEL_HIKVISION_USB3_BACKEND"), std::string::npos);
    EXPECT_EQ(native->create_calls, 0);
    EXPECT_EQ(fallback->create_calls, 1);
}

/// @brief 取值大小写不敏感；未知值不改变默认（仍由原生后端接管）。
TEST(HikvisionUsb3BackendSwitch, EnvParsingIsCaseInsensitiveAndStrict) {
    {
        ScopedUsb3BackendEnv env("MVS");
        EXPECT_TRUE(usb3_mvs_backend_requested());
    }
    {
        ScopedUsb3BackendEnv env("bogus");
        EXPECT_FALSE(usb3_mvs_backend_requested());
    }
    {
        ScopedUsb3BackendEnv env("");
        EXPECT_FALSE(usb3_mvs_backend_requested());
    }
}
#endif // DIESEL_HIKVISION_HAS_NATIVE_USB3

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

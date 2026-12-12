#include "diesel/platform/driver/hikvision/camera.hpp"

#include <cstdint>
#include <cstdio>
#include <memory>
#include <new>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "camera_factory.hpp"
#include "hikvision/mvs_api.hpp"

#if DIESEL_HIKVISION_HAS_NATIVE_USB3
#include "hikvision/native_mvs_api.hpp"
#endif

namespace diesel::platform::driver::hikvision::detail {

namespace {

using adapted::Transport;

/// @brief 把一侧枚举结果转成可嵌进错误消息的短描述（保留失败侧来源）。
std::string describe_enum_side(const Result<std::vector<DeviceDescriptor>>& result,
                               std::string_view side) {
    if (result.ok()) {
        return std::string(side) + "：未发现设备";
    }
    return std::string(side) + "：枚举失败（" + result.error().message + "）";
}

} // namespace

/**
 * @brief 合并 USB3 与 GigE 两侧的枚举结果（`kAny` 语义，公开以便单测）。
 *
 * 语义（审计 P1-5）：
 * - 任一侧有设备即成功，USB3 设备排在前面；
 * - 只有一侧有设备、另一侧失败时，成功结果保留，同时把失败侧原因打到
 *   stderr（Result 无法同时携带成功值和诊断，因此用日志留痕，不再静默丢弃）；
 * - 两侧都没有设备时返回错误：错误码取第一个非 `kSdkUnavailable` 的真实
 *   错误（USB3 优先）；两侧都是「未发现设备」或「SDK 未启用」时用
 *   `kDeviceNotFound`；错误消息始终带 USB3/GigE 两侧来源。
 */
Result<std::vector<DeviceDescriptor>>
merge_any_enumerations(Result<std::vector<DeviceDescriptor>> usb3,
                       Result<std::vector<DeviceDescriptor>> gige) {
    std::vector<DeviceDescriptor> merged;
    if (usb3.ok()) {
        merged.insert(merged.end(), std::make_move_iterator(usb3.value().begin()),
                      std::make_move_iterator(usb3.value().end()));
    }
    if (gige.ok()) {
        merged.insert(merged.end(), std::make_move_iterator(gige.value().begin()),
                      std::make_move_iterator(gige.value().end()));
    }
    if (!merged.empty()) {
        // 成功路径没有 message 字段：把失败侧原因写到 stderr，避免静默丢弃。
        if (!usb3.ok()) {
            std::fprintf(stderr, "[hikvision] kAny 枚举：USB3 侧失败：code=%d message=%s\n",
                         static_cast<int>(usb3.error().code), usb3.error().message.c_str());
        }
        if (!gige.ok()) {
            std::fprintf(stderr, "[hikvision] kAny 枚举：GigE 侧失败：code=%d message=%s\n",
                         static_cast<int>(gige.error().code), gige.error().message.c_str());
        }
        return Result<std::vector<DeviceDescriptor>>::success(std::move(merged));
    }

    ErrorCode code = ErrorCode::kDeviceNotFound;
    if (!usb3.ok() && usb3.error().code != ErrorCode::kSdkUnavailable) {
        code = usb3.error().code;
    } else if (!gige.ok() && gige.error().code != ErrorCode::kSdkUnavailable) {
        code = gige.error().code;
    }
    const std::string message = "枚举完成但两侧都没有设备（" + describe_enum_side(usb3, "USB3") +
                                "；" + describe_enum_side(gige, "GigE") + "）";
    return Result<std::vector<DeviceDescriptor>>::failure(make_error(code, message));
}

namespace {

/// @brief 分派句柄魔数（"DISP"），拒绝把后端原生句柄直接交给分派器。
constexpr std::uint32_t kDispatchHandleMagic = 0x44495350U;

/**
 * @brief 按 `DeviceDescriptor::transport` 把调用转发给 MVS 或原生 USB3 后端。
 *
 * `kUsb3` 只走原生后端；`kGigE` 只走 MVS（或 stub）；`kAny` 合并两侧枚举
 * （见 `merge_any_enumerations`），但设备句柄仍按 `transport` 路由到唯一后端。
 * 句柄里记住创建它的后端，后续所有操作都回到同一个后端，避免一个设备的
 * open/close 跨后端。
 */
class DispatchMvsApi final : public MvsApi {
  public:
    DispatchMvsApi(std::shared_ptr<MvsApi> native_backend, std::shared_ptr<MvsApi> fallback)
        : native_(std::move(native_backend)), fallback_(std::move(fallback)) {
    }

    Result<std::vector<DeviceDescriptor>> enumerate(adapted::Transport transport) override {
        if (transport == adapted::Transport::kUsb3) {
            return (native_ != nullptr ? native_ : fallback_)->enumerate(transport);
        }
        if (transport == adapted::Transport::kAny && native_ != nullptr) {
            return merge_any_enumerations(native_->enumerate(transport),
                                          fallback_->enumerate(transport));
        }
        return fallback_->enumerate(transport);
    }

    Result<void*> create_handle(const DeviceDescriptor& device) override {
        MvsApi* backend = backend_for(device.transport);
        auto inner = backend->create_handle(device);
        if (!inner.ok()) {
            return inner;
        }
        auto* handle = new (std::nothrow) Handle();
        if (handle == nullptr) {
            backend->destroy_handle(inner.value());
            return Result<void*>::failure(make_error(ErrorCode::kInternal, "分派句柄分配失败"));
        }
        handle->backend = backend;
        handle->inner = inner.value();
        handle->transport = device.transport;
        return static_cast<void*>(handle);
    }

    void destroy_handle(void* raw) noexcept override {
        Handle* handle = static_cast<Handle*>(raw);
        if (raw == nullptr) {
            return;
        }
        if (handle->magic != kDispatchHandleMagic) {
            return;
        }
        handle->magic = 0;
        if (handle->backend != nullptr) {
            handle->backend->destroy_handle(handle->inner);
        }
        delete handle;
    }

    Result<void> open_device(void* raw) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->open_device(handle.value()->inner);
    }

    Result<void> close_device(void* raw) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->close_device(handle.value()->inner);
    }

    void register_exception(void* raw, ExceptionCallback callback, void* user) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return;
        }
        handle.value()->backend->register_exception(handle.value()->inner, callback, user);
    }

    Result<void> set_int(void* raw, std::string_view node, std::int64_t value) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->set_int(handle.value()->inner, node, value);
    }

    Result<std::int64_t> get_int(void* raw, std::string_view node) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<std::int64_t>::failure(handle.error());
        }
        return handle.value()->backend->get_int(handle.value()->inner, node);
    }

    Result<void> set_float(void* raw, std::string_view node, double value) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->set_float(handle.value()->inner, node, value);
    }

    Result<double> get_float(void* raw, std::string_view node) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<double>::failure(handle.error());
        }
        return handle.value()->backend->get_float(handle.value()->inner, node);
    }

    Result<void> set_bool(void* raw, std::string_view node, bool value) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->set_bool(handle.value()->inner, node, value);
    }

    Result<bool> get_bool(void* raw, std::string_view node) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<bool>::failure(handle.error());
        }
        return handle.value()->backend->get_bool(handle.value()->inner, node);
    }

    Result<void> set_enum_by_string(void* raw, std::string_view node,
                                    std::string_view value) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->set_enum_by_string(handle.value()->inner, node, value);
    }

    Result<std::string> get_enum(void* raw, std::string_view node) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<std::string>::failure(handle.error());
        }
        return handle.value()->backend->get_enum(handle.value()->inner, node);
    }

    Result<void> set_image_node_count(void* raw, std::uint32_t count) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->set_image_node_count(handle.value()->inner, count);
    }

    Result<void> start_grabbing(void* raw) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->start_grabbing(handle.value()->inner);
    }

    Result<void> stop_grabbing(void* raw) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->stop_grabbing(handle.value()->inner);
    }

    Result<std::unique_ptr<FrameView>> get_frame(void* raw, std::uint32_t timeout_ms) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<std::unique_ptr<FrameView>>::failure(handle.error());
        }
        return handle.value()->backend->get_frame(handle.value()->inner, timeout_ms);
    }

    void free_frame(void* raw, std::unique_ptr<FrameView> frame) noexcept override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return;
        }
        handle.value()->backend->free_frame(handle.value()->inner, std::move(frame));
    }

    Result<std::uint32_t> optimal_packet_size(void* raw) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<std::uint32_t>::failure(handle.error());
        }
        return handle.value()->backend->optimal_packet_size(handle.value()->inner);
    }

    Result<void> trigger_software(void* raw) override {
        auto handle = require_handle(raw);
        if (!handle.ok()) {
            return Result<void>::failure(handle.error());
        }
        return handle.value()->backend->trigger_software(handle.value()->inner);
    }

    std::uint32_t sdk_version() const noexcept override {
        return fallback_ == nullptr ? 0 : fallback_->sdk_version();
    }

  private:
    struct Handle {
        std::uint32_t magic = kDispatchHandleMagic;
        MvsApi* backend = nullptr;
        void* inner = nullptr;
        adapted::Transport transport = adapted::Transport::kAny;
    };

    MvsApi* backend_for(adapted::Transport transport) const {
        if (transport == adapted::Transport::kUsb3 && native_ != nullptr) {
            return native_.get();
        }
        return fallback_.get();
    }

    Result<Handle*> require_handle(void* raw) const {
        if (raw == nullptr) {
            return Result<Handle*>::failure(
                make_error(ErrorCode::kInvalidArgument, "相机句柄为空"));
        }
        Handle* handle = static_cast<Handle*>(raw);
        if (handle->magic != kDispatchHandleMagic) {
            return Result<Handle*>::failure(
                make_error(ErrorCode::kInvalidArgument, "相机句柄不是平台分派句柄"));
        }
        return handle;
    }

    std::shared_ptr<MvsApi> native_;
    std::shared_ptr<MvsApi> fallback_;
};

} // namespace

std::shared_ptr<MvsApi> make_platform_mvs_api() {
#if DIESEL_HIKVISION_HAS_NATIVE_USB3
    // 原生后端与 MVS 共存：USB3 走 libusb 控制通道，GigE 继续交给 MVS（或 stub）。
    return std::make_shared<DispatchMvsApi>(make_native_mvs_api(), make_mvs_api());
#else
    return make_mvs_api();
#endif
}

} // namespace diesel::platform::driver::hikvision::detail

namespace diesel::platform::driver::hikvision {

Result<std::unique_ptr<adapted::Camera>> make_camera(const adapted::CameraConfig& config) {
    return detail::make_camera(config, detail::make_platform_mvs_api());
}

} // namespace diesel::platform::driver::hikvision

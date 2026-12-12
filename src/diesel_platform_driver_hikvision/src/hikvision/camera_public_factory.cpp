#include "diesel/platform/driver/hikvision/camera.hpp"

#include <cstdint>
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

/// @brief 分派句柄魔数（"DISP"），拒绝把后端原生句柄直接交给分派器。
constexpr std::uint32_t kDispatchHandleMagic = 0x44495350U;

/**
 * @brief 按 `DeviceDescriptor::transport` 把调用转发给 MVS 或原生 USB3 后端。
 *
 * 只有 `kUsb3` 会走原生后端；`kGigE`/`kAny` 保持原 MVS（或 stub）行为，
 * 因此接入原生后端不改变现有 GigE 路径。句柄里记住创建它的后端，
 * 后续所有操作都回到同一个后端，避免一个设备的 open/close 跨后端。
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
            auto usb3 = native_->enumerate(transport);
            auto gige = fallback_->enumerate(transport);
            if (usb3.ok() && gige.ok()) {
                std::vector<DeviceDescriptor> merged = std::move(usb3.value());
                merged.insert(merged.end(), std::make_move_iterator(gige.value().begin()),
                              std::make_move_iterator(gige.value().end()));
                return merged;
            }
            if (usb3.ok()) {
                return usb3;
            }
            if (gige.ok()) {
                return gige;
            }
            // 两边都失败时优先报非「SDK 未启用」的那个：USB3 有权限/硬件错误时
            // 不能因为 MVS 是 stub 就把真实原因盖掉。
            if (usb3.error().code != ErrorCode::kSdkUnavailable) {
                return Result<std::vector<DeviceDescriptor>>(usb3.error());
            }
            return Result<std::vector<DeviceDescriptor>>(gige.error());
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

#include "diesel/platform/driver/hikvision/camera.hpp"

#include <cstdint>
#include <cstdlib>
#include <memory>
#include <new>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include "camera_factory.hpp"
#include "hikvision/mvs_api.hpp"

#if DIESEL_HIKVISION_HAS_NATIVE_USB3
#include "hikvision/native_mvs_api.hpp"
#endif

namespace diesel::platform::driver::hikvision::detail {

namespace {

/// @brief 现场切回 MVS 的开关；默认（未设置）由原生 USB3 后端接管。
constexpr const char* kUsb3BackendEnv = "DIESEL_HIKVISION_USB3_BACKEND";

/// @brief 错误文案里说明「为什么又走了 MVS」，避免现场误以为是后端丢了设备。
constexpr const char* kUsb3BackendSwitchNote =
    "USB3 已由环境变量 DIESEL_HIKVISION_USB3_BACKEND=mvs 切回 MVS 后端（默认由原生 "
    "USB3 后端接管）";

using adapted::Transport;

/// @brief 该传输层是否涉及 USB3（切回 MVS 的提示只对这两者有语义）。
bool involves_usb3(Transport transport) noexcept {
    return transport == Transport::kUsb3 || transport == Transport::kAny;
}

/// @brief 把一侧枚举结果转成可嵌进错误消息的短描述（保留失败侧来源）。
std::string describe_enum_side(const Result<std::vector<DeviceDescriptor>>& result,
                               std::string_view side) {
    if (result.ok()) {
        return std::string(side) + "：未发现设备";
    }
    return std::string(side) + "：枚举失败（" + result.error().message + "）";
}

/**
 * @brief 在失败结果上追加「被环境变量切回 MVS」的说明（成功路径无 message 可挂）。
 *
 * 保持原错误码不变：切回 MVS 只是缩小了后端范围，真正的失败原因（SDK 未编入、
 * 无权限、无设备）仍由原错误码与消息承载。
 */
template <typename T> Result<T> annotate_backend_switch(Result<T> result, Transport transport) {
    if (result.ok() || !involves_usb3(transport)) {
        return result;
    }
    auto error = result.error();
    if (!error.message.empty()) {
        error.message += "；";
    }
    error.message += kUsb3BackendSwitchNote;
    return Result<T>::failure(std::move(error));
}

} // namespace

/**
 * @brief 合并 USB3 与 GigE 两侧的枚举结果（`kAny` 语义，公开以便单测）。
 *
 * 语义（审计 P1-5）：
 * - 任一侧有设备即成功，USB3 设备排在前面；
 * - 合并按 `serial` 去重：非空 serial 只保留首次出现（USB3 侧优先），serial
 *   为空（读不到 iSerialNumber）的条目不去重，避免误并不同相机；
 * - 只有一侧有设备、另一侧失败时，成功结果保留。成功分支的 `Result` 不携带
 *   message，因此这里不再向 stderr 打印诊断（库代码不写标准流）；需要失败侧
 *   原因时分别 `enumerate(kUsb3)` / `enumerate(kGigE)`；
 * - 两侧都没有设备时返回错误：错误码取第一个非 `kSdkUnavailable` 的真实
 *   错误（USB3 优先）；两侧都是「未发现设备」或「SDK 未启用」时用
 *   `kDeviceNotFound`；错误消息始终带 USB3/GigE 两侧来源。
 */
Result<std::vector<DeviceDescriptor>>
merge_any_enumerations(Result<std::vector<DeviceDescriptor>> usb3,
                       Result<std::vector<DeviceDescriptor>> gige) {
    std::vector<DeviceDescriptor> merged;
    std::unordered_set<std::string> seen_serials;
    const auto append = [&merged, &seen_serials](std::vector<DeviceDescriptor>& devices) {
        for (auto& device : devices) {
            if (!device.serial.empty() && !seen_serials.insert(device.serial).second) {
                continue;
            }
            merged.push_back(std::move(device));
        }
    };
    if (usb3.ok()) {
        append(usb3.value());
    }
    if (gige.ok()) {
        append(gige.value());
    }
    if (!merged.empty()) {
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
        : native_(std::move(native_backend)), fallback_(std::move(fallback)),
          native_takeover_usb3_(!usb3_mvs_backend_requested()) {
    }

    Result<std::vector<DeviceDescriptor>> enumerate(adapted::Transport transport) override {
        if (!native_takeover_usb3_) {
            // 全场切回 MVS：完全不接管 USB3，也不做 kAny 合并（与引入原生后端前一致）。
            return annotate_backend_switch(fallback_->enumerate(transport), transport);
        }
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
            return annotate_backend_switch(std::move(inner), device.transport);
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
        if (transport == adapted::Transport::kUsb3 && native_takeover_usb3_ && native_ != nullptr) {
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
    /// 是否由原生后端接管 USB3；`DIESEL_HIKVISION_USB3_BACKEND=mvs` 时为 false。
    bool native_takeover_usb3_ = true;
};

} // namespace

bool usb3_mvs_backend_requested() {
    const char* raw = std::getenv(kUsb3BackendEnv);
    if (raw == nullptr) {
        return false;
    }
    std::string value(raw);
    // 大小写不敏感：`MVS`/`Mvs` 都算，避免现场因大小写误判而仍被原生后端接管。
    for (char& c : value) {
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c - 'A' + 'a');
        }
    }
    return value == "mvs";
}

#if DIESEL_HIKVISION_HAS_NATIVE_USB3
std::shared_ptr<MvsApi> make_dispatch_mvs_api(std::shared_ptr<MvsApi> native_backend,
                                              std::shared_ptr<MvsApi> fallback) {
    return std::make_shared<DispatchMvsApi>(std::move(native_backend), std::move(fallback));
}
#endif

std::shared_ptr<MvsApi> make_platform_mvs_api() {
#if DIESEL_HIKVISION_HAS_NATIVE_USB3
    // 原生后端与 MVS 共存：默认由原生后端接管 USB3（libusb 控制通道），GigE 继续交给
    // MVS（或 stub）；`DIESEL_HIKVISION_USB3_BACKEND=mvs` 可把 USB3 切回 MVS。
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

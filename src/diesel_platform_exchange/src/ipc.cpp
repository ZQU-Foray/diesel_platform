#include "diesel/platform/exchange/ipc.hpp"

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <utility>

namespace diesel::platform::exchange {
namespace {

/// @brief 进程级「设备 → Source 名称」注册表。
///
/// 同一 `Device*` 只允许一个 `Source`（§6.1）。键取 `Device*`：调用方以
/// `shared_ptr` 持有设备，`Source` 在绑定期内持有一份强引用，槽位存活期间地址必然有效。
class BindingRegistry {
  public:
    static BindingRegistry& instance() {
        // 函数内静态：与 Source 的析构时机解耦，不受退出期静态析构顺序影响。
        static BindingRegistry registry;
        return registry;
    }

    /// @brief 占位绑定；已被占用时返回 `kInvalidArgument` + `device already bound`。
    Result<void> bind(const void* device, std::string name, std::shared_ptr<const void> keep_alive) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto existing = entries_.find(device);
        if (existing != entries_.end()) {
            std::string message = std::string(kDeviceAlreadyBoundMessage) + ": '" +
                                  existing->second.name + "' already consumes this device";
            return Result<void>::failure(
                make_error(ErrorCode::kInvalidArgument, std::move(message)));
        }
        Binding& binding = entries_[device];
        binding.name = std::move(name);
        binding.keep_alive = std::move(keep_alive);
        return Result<void>::success();
    }

    void unbind(const void* device) noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        entries_.erase(device);
    }

  private:
    struct Binding {
        std::string name;
        std::shared_ptr<const void> keep_alive;
    };

    std::mutex mutex_;
    std::map<const void*, Binding> entries_;
};

/// @brief 解绑守卫：`Source` 无论怎样析构都恰好解绑一次。
class BindingGuard {
  public:
    explicit BindingGuard(const void* device) noexcept : device_(device) {
    }
    BindingGuard(const BindingGuard&) = delete;
    BindingGuard& operator=(const BindingGuard&) = delete;
    ~BindingGuard() {
        BindingRegistry::instance().unbind(device_);
    }

  private:
    const void* device_;
};

/// @brief 直通 Source：一次 `read` 原样转给设备，返回设备给出的同一租约。
template <typename FrameT, typename DeviceT> class PassthroughSource final : public Source<FrameT> {
  public:
    static_assert(std::is_base_of_v<adapted::Device, DeviceT>,
                  "PassthroughSource only wraps adapted::Device subclasses");

    PassthroughSource(const void* device, std::shared_ptr<DeviceT> raw, std::string name)
        // 成员按声明逆序析构：binding_ 最后析构，设备强引用晚于解绑释放。
        : binding_(device), device_(std::move(raw)), name_(std::move(name)) {
    }

    Result<void> read(adapted::FrameLease<FrameT>& out, time::Duration timeout) override {
        return device_->read(out, timeout);
    }

    std::string_view name() const noexcept override {
        return name_;
    }

  private:
    BindingGuard binding_;
    std::shared_ptr<DeviceT> device_;
    std::string name_;
};

/// @brief 设备诊断名：优先序列号，回退 frame_id；两者都缺时用类型名。
std::string describe(const adapted::Device& device) {
    const adapted::SensorInfo info = device.info();
    if (!info.serial.empty()) {
        return "device:" + info.serial;
    }
    return "device:" + info.frame_id;
}

/// @brief 先占位、再构造 Source；构造失败时由 `BindingGuard` 解绑。
template <typename FrameT, typename DeviceT>
Result<std::unique_ptr<Source<FrameT>>> make_bound_source(std::shared_ptr<DeviceT> device) {
    static_assert(std::is_base_of_v<adapted::Device, DeviceT>,
                  "make_bound_source only wraps adapted::Device subclasses");
    const void* key = device.get();
    std::string name = describe(*device);
    Result<void> bound = BindingRegistry::instance().bind(
        key, name, std::shared_ptr<const void>(device, device.get()));
    if (!bound.ok()) {
        return Result<std::unique_ptr<Source<FrameT>>>::failure(bound.error());
    }
    std::unique_ptr<Source<FrameT>> source(
        new PassthroughSource<FrameT, DeviceT>(key, std::move(device), std::move(name)));
    return Result<std::unique_ptr<Source<FrameT>>>(std::move(source));
}

} // namespace

Result<std::unique_ptr<Source<adapted::ImageFrame>>> make_source(
    std::shared_ptr<adapted::Camera> device) {
    if (device == nullptr) {
        return Result<std::unique_ptr<Source<adapted::ImageFrame>>>::failure(
            make_error(ErrorCode::kInvalidArgument, "make_source: camera must not be null"));
    }
    return make_bound_source<adapted::ImageFrame>(std::move(device));
}

Result<std::unique_ptr<Source<adapted::PointCloudFrame>>> make_source(
    std::shared_ptr<adapted::Lidar> device) {
    if (device == nullptr) {
        return Result<std::unique_ptr<Source<adapted::PointCloudFrame>>>::failure(
            make_error(ErrorCode::kInvalidArgument, "make_source: lidar must not be null"));
    }
    return make_bound_source<adapted::PointCloudFrame>(std::move(device));
}

} // namespace diesel::platform::exchange
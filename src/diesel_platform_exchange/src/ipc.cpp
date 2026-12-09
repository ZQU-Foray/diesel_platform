#include "diesel/platform/exchange/ipc.hpp"

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <typeinfo>
#include <utility>

namespace diesel::platform::exchange {
namespace {

/// @brief 解绑守卫：`Source` 无论怎样析构都恰好解绑一次。
class BindingGuard {
  public:
    explicit BindingGuard(const void* device) noexcept : device_(device) {
    }
    BindingGuard(const BindingGuard&) = delete;
    BindingGuard& operator=(const BindingGuard&) = delete;
    ~BindingGuard() {
        detail::unbind_device(device_);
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
        // §6.1：不做任何拷贝、不重写时间字段、不重映射错误——原样返回设备的结果。
        Result<void> result = device_->read(out, timeout);
        if (result.ok() && out) {
            // 只为 time_info() 记住同步状态；帧本身仍原样交付。
            sync_.store(out->sync, std::memory_order_relaxed);
        }
        return result;
    }

    std::string_view name() const noexcept override {
        return name_;
    }

    /// @brief 由最近一次成功 `read()` 的帧 `sync` 推导（§6.3）。
    ///
    /// 只存一个 `TimestampSync`（四字节枚举），单消费者线程写、任意线程可读；
    /// `sync_` 用原子量避免 `read()` 线程与诊断线程之间的数据竞争，
    /// 本函数只做一次原子读 + 一次 constexpr 纯函数映射，不加锁、不阻塞。
    adapted::TimeInfo time_info() const override {
        return adapted::make_time_info(sync_.load(std::memory_order_relaxed));
    }

  private:
    BindingGuard binding_;
    std::shared_ptr<DeviceT> device_;
    std::string name_;
    /// @brief 最近一帧的同步状态；从未读到帧时保持 `kUnknown`（§6.3 未读到帧行）。
    std::atomic<adapted::TimestampSync> sync_{adapted::TimestampSync::kUnknown};
};

/// @brief 先占位、再构造 Source；构造失败时由 `BindingGuard` 解绑。
template <typename FrameT, typename DeviceT>
Result<std::unique_ptr<Source<FrameT>>> make_bound_source(std::shared_ptr<DeviceT> device) {
    static_assert(std::is_base_of_v<adapted::Device, DeviceT>,
                  "make_bound_source only wraps adapted::Device subclasses");
    const void* key = device.get();
    std::string name = detail::describe_device(*device);
    Result<void> bound =
        detail::bind_device(key, name, std::shared_ptr<const void>(device, device.get()));
    if (!bound.ok()) {
        return Result<std::unique_ptr<Source<FrameT>>>::failure(bound.error());
    }
    std::unique_ptr<Source<FrameT>> source(
        new PassthroughSource<FrameT, DeviceT>(key, std::move(device), std::move(name)));
    return Result<std::unique_ptr<Source<FrameT>>>(std::move(source));
}

} // namespace

Result<std::unique_ptr<Source<adapted::ImageFrame>>>
make_source(std::shared_ptr<adapted::Camera> device) {
    if (device == nullptr) {
        return Result<std::unique_ptr<Source<adapted::ImageFrame>>>::failure(
            make_error(ErrorCode::kInvalidArgument, "make_source: camera must not be null"));
    }
    return make_bound_source<adapted::ImageFrame>(std::move(device));
}

Result<std::unique_ptr<Source<adapted::PointCloudFrame>>>
make_source(std::shared_ptr<adapted::Lidar> device) {
    if (device == nullptr) {
        return Result<std::unique_ptr<Source<adapted::PointCloudFrame>>>::failure(
            make_error(ErrorCode::kInvalidArgument, "make_source: lidar must not be null"));
    }
    return make_bound_source<adapted::PointCloudFrame>(std::move(device));
}

} // namespace diesel::platform::exchange

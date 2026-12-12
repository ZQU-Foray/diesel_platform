#include "diesel/platform/exchange/ipc.hpp"

#include <atomic>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>

#include "diesel/platform/exchange/binding.hpp"

namespace diesel::platform::exchange {
namespace {

/// @brief 直通 Source：一次 `read` 原样转给设备，返回设备给出的同一租约。
template <typename FrameT, typename DeviceT> class PassthroughSource final : public Source<FrameT> {
  public:
    static_assert(std::is_base_of_v<adapted::Device, DeviceT>,
                  "PassthroughSource only wraps adapted::Device subclasses");

    /// @brief 接管一份已生效的绑定。
    ///
    /// **成员声明顺序**（C++ 逆序析构：后声明的先析构）：`binding_` 声明在 `device_`
    /// （以及任何要被解绑释放的强引用成员）**之后**，于是 `binding_` 先析构、
    /// 解绑发生在 `device_` 强引用释放之前。这样设备在解绑之后、Source 析构流程的锁外回收。
    ///
    /// 需要说清的是：**锁内析构的安全性不来自这里的声明顺序**，而来自绑定表接口
    /// 本身——`unbind_device()` 在互斥锁内只把条目摘出，条目（含 `keep_alive`）在
    /// 锁外析构，因此无论谁持有最后一份强引用，`~Device` 都不会落进绑定表互斥锁。
    /// 本处顺序保证的是另一件事：**解绑时设备必然存活**（否则 `unbind_device()`
    /// 拿到的是已销毁对象的地址）。变异实验（把 `binding_` 挪到 `device_` 之前）
    /// 证实：锁内安全不随顺序变化，但顺序写错会导致设备强引用先被释放、守卫再去
    /// 解绑，ipc 基础功能直接段错误并伴随 `-Wreorder`——所以顺序仍按本条契约保持。
    ///
    /// 初始化列表顺序与声明顺序一致：先 `device_`，再借用它的地址构造 `binding_`。
    ///
    /// @param key 绑定表键（`Device*`）。
    /// @param raw 设备强引用（接管所有权）；同时作为守卫的引用计数份额。
    /// @param name 设备诊断名。
    PassthroughSource(const void* key, std::shared_ptr<DeviceT> raw, std::string name)
        : device_(std::move(raw)), name_(std::move(name)),
          binding_(key, std::shared_ptr<const void>(device_, device_.get())) {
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

    /// @brief 守卫，用于在构造成功后登记绑定条目。
    detail::BindingGuard& binding() noexcept {
        return binding_;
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
    /// @brief 设备强引用（Source 侧所有权）。
    std::shared_ptr<DeviceT> device_;
    std::string name_;
    /// @brief 最近一帧的同步状态；从未读到帧时保持 `kUnknown`（§6.3 未读到帧行）。
    std::atomic<adapted::TimestampSync> sync_{adapted::TimestampSync::kUnknown};
    /// @brief 绑定守卫；**最后一个成员**，因此最先析构。
    ///
    /// 只是必须排在 `device_` 之后：逆序析构时守卫先于 `device_` 析构，解绑那一刻
    /// 设备强引用仍在，`unbind_device()` 拿到的是活对象的地址。锁内析构本身已由
    /// `unbind_device()` 承接，与顺序无关（见构造器注释）。放在末尾只是让契约更显眼。
    detail::BindingGuard binding_;
};

/**
 * @brief 构造 Source，并把它的绑定登记进绑定表；任何失败都不留残余绑定。
 *
 * 构造顺序：先构造 Source（守卫不碰绑定表），成功后再登记。这样：
 * - `std::make_unique` 因 `bad_alloc` 失败时没有绑定可泄漏；
 * - 登记失败时 Source 随作用域析构，守卫尚未登记所以不会误删别人的条目；
 * - 登记成功后条目归属交给 Source 的守卫，`Source` 析构即解绑。
 */
template <typename FrameT, typename DeviceT>
Result<std::unique_ptr<Source<FrameT>>> make_bound_source(std::shared_ptr<DeviceT> device) {
    static_assert(std::is_base_of_v<adapted::Device, DeviceT>,
                  "make_bound_source only wraps adapted::Device subclasses");
    const void* key = device.get();
    const std::string name = detail::describe_device(*device);
    auto source =
        std::make_unique<PassthroughSource<FrameT, DeviceT>>(key, std::move(device), name);
    Result<void> bound = source->binding().bind(name);
    if (!bound.ok()) {
        return Result<std::unique_ptr<Source<FrameT>>>::failure(bound.error());
    }
    std::unique_ptr<Source<FrameT>> result = std::move(source);
    return Result<std::unique_ptr<Source<FrameT>>>(std::move(result));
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

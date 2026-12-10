#include "diesel/platform/exchange/binding.hpp"

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <typeinfo>
#include <utility>

// 设备绑定表是 ipc 与 ros 两个通道共享的唯一真理源（§6.1：「同一 Device 只允许
// 一个 Source」）。它编译进 exchange_ipc 与 exchange_ros **两个** target：
// - 若只放进 ipc，exchange_ros 就必须 PUBLIC 依赖 exchange_ipc，那么只想用 ros
//   通道的下游会被迫拉入 ipc 通道，与「通道可插拔」相悖；
// - ros 因此不依赖 ipc，两个通道的绑定表由**链接器**合成一张：
//   · 两个 STATIC 库（.a）同时链进同一个可执行文件时，`binding.o` 里的同一组
//     外部符号只被选中一次（静态链接对重复符号去重），进程里只有一张表；
//   · 两个 .so 各带一份 `binding.o`、但由默认链接方式加载时，注册表的静态实例
//     仍是同一个外部符号，进程里同样只有一张表（2026-12-10 以 SHARED 组合实测：
//     ipc 侧绑定后 ros 侧重绑仍被拒，跨.so 的共用表用例通过）；
//   · 只有把注册表的符号隔离起来才会分裂成两张表：`-Bsymbolic`、
//     `--exclude-libs`、或给注册表加 hidden 可见性——这类组合本仓未构造，属未实测。
// 因此「一 Device 一 Source」在默认链接方式下（无论静态库还是 .so）都成立；
// 它依赖链接器的符号解析行为，没有编译期保证。若将来某个通道改成按插件方式加载
// 并做了符号隔离，必须重新评估——届时宜把绑定表提成单独的共享 target。
namespace diesel::platform::exchange {
namespace detail {
namespace {

/// @brief 进程级「设备 → Source 名称」注册表。
///
/// 同一 `Device*` 只允许一个 `Source`（§6.1）。键取 `Device*`：调用方以
/// `shared_ptr` 持有设备，绑定期内由绑定表与 `Source` 各持一份强引用，
/// 槽位存活期间地址必然有效。
class BindingRegistry {
  public:
    static BindingRegistry& instance() {
        // 函数内静态：与 Source 的析构时机解耦，不受退出期静态析构顺序影响。
        static BindingRegistry registry;
        return registry;
    }

    /// @brief 占位绑定；已被占用时返回 `kInvalidArgument` + `device already bound`。
    ///
    /// `keep_alive` 以引用计数份额的形式存入：持有该条目的 `BindingGuard` 也持有一份，
    /// 份额全部释放后设备才真正析构。
    Result<void> bind(const void* device, std::string name,
                      std::shared_ptr<const void> keep_alive) {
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

    /// @brief 丢弃 `device` 的条目；未绑定也安全。
    void unbind(const void* device) noexcept {
        std::lock_guard<std::mutex> lock(mutex_);
        // 注意：设备若在这里被销毁，`~Device`（含取流线程 join）会在锁内执行。
        // 本包的 Source 不会走到这条路径：解绑前守卫与 `Source::device_` 各持一份
        // 设备强引用，最后一份在 `Source` 析构流程的锁外释放（见 binding.hpp）。
        // `unbind_device()` 作为内部接口保留「不带强引用」的原始语义，供诊断/测试用。
        entries_.erase(device);
    }

    /// @brief 只读查询：该键是否仍被占用。
    bool is_bound(const void* device) {
        std::lock_guard<std::mutex> lock(mutex_);
        return entries_.find(device) != entries_.end();
    }

  private:
    struct Binding {
        std::string name;
        std::shared_ptr<const void> keep_alive;
    };

    std::mutex mutex_;
    std::map<const void*, Binding> entries_;
};

} // namespace

BindingGuard::~BindingGuard() {
    release();
}

Result<void> BindingGuard::bind(std::string name) {
    // `keep_alive_` 为空表示只借用键（或没有设备可保活）：不登记条目，也不解绑。
    if (!keep_alive_) {
        return Result<void>::success();
    }
    Result<void> bound = bind_device(key_, std::move(name), keep_alive_);
    if (!bound.ok()) {
        return bound;
    }
    bound_ = true;
    return Result<void>::success();
}

void BindingGuard::release() noexcept {
    if (!bound_) {
        return;
    }
    bound_ = false;
    // 先让注册表丢掉条目：本对象此刻仍持有 `keep_alive_`，所以这里**不可能**触发
    // 设备析构——`~Device` 的取流线程 join 不会发生在绑定表互斥锁内。
    unbind_device(key_);
    // 最后才放掉本对象那份份额。`Source::device_` 更晚析构，因此解绑时设备必然
    // 存活，设备在解绑之后、锁外回收。
    keep_alive_.reset();
}

Result<void> bind_device(const void* device, std::string name,
                         std::shared_ptr<const void> keep_alive) {
    return BindingRegistry::instance().bind(device, std::move(name), std::move(keep_alive));
}

void unbind_device(const void* device) noexcept {
    BindingRegistry::instance().unbind(device);
}

bool is_device_bound(const void* device) noexcept {
    return BindingRegistry::instance().is_bound(device);
}

std::string describe_device(const adapted::Device& device) {
    const adapted::SensorInfo info = device.info();
    if (!info.serial.empty()) {
        return "device:" + info.serial;
    }
    if (!info.frame_id.empty()) {
        return "device:" + info.frame_id;
    }
    // 两者都缺（未完成适配的 Fake）时回退到静态类型名，保证诊断信息不为空。
    return "device:" + std::string(typeid(device).name());
}

} // namespace detail
} // namespace diesel::platform::exchange

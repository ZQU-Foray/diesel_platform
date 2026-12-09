#include "diesel/platform/exchange/source.hpp"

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
// - 若各放一份，两张表互相看不见，同一设备可被 ipc 与 ros 各绑一次，违背契约。
// 因此两边各自携带同一份实现，且只有 make_* 内部会调用它。
namespace diesel::platform::exchange {
namespace detail {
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

} // namespace

Result<void> bind_device(const void* device, std::string name,
                         std::shared_ptr<const void> keep_alive) {
    return BindingRegistry::instance().bind(device, std::move(name), std::move(keep_alive));
}

void unbind_device(const void* device) noexcept {
    BindingRegistry::instance().unbind(device);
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

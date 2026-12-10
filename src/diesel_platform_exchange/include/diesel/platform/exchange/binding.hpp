#pragma once

#include <memory>
#include <string>
#include <utility>

#include "diesel/platform/exchange/source.hpp"

namespace diesel::platform::exchange {
namespace detail {

/**
 * @brief 绑定守卫：`Source` 持有它，`Source` 析构即解绑。
 *
 * 语义（精确版）：
 * - 构造时完全不做绑定表操作，只记下键与设备强引用；**绑定条目由 `bind()` 登记**，
 *   只有登记成功的对象才会在析构时解绑。这样构造永远不会失败，也不会误删别人的条目；
 * - `bind()` 之后本对象持有条目在 Source 侧的全部归属：设备强引用的引用计数份额；
 * - 析构（含未 `bind()` 的情况）：先让注册表丢掉条目，**此时本对象仍持有设备强
 *   引用**，所以 `~Device`（join 取流线程）不可能发生在绑定表互斥锁内；随后释放
 *   本对象的份额，设备在其后、锁外回收。
 *
 * 绑定的完整流程（见 `ipc.cpp` / `ros_source.cpp`）：
 * 1. 在成员初始化列表里（在 `device_` 之后）构造守卫，拿到设备强引用的一份份额；
 * 2. 构造函数体内 `bind()` 登记条目，失败则返回 `Result` 错误；
 * 3. `Source` 构造成功后守卫成为其成员；成员按**声明逆序**析构：守卫声明在
 *    `device_` 之后 → 先于 `device_` 析构 → 解绑时设备强引用仍在，之后 `device_`
 *    析构时设备才被销毁。
 *
 * 安全性真正的来源是 `release()` 的**两步顺序**：先 `unbind_device()` 让注册表丢掉
 * 条目，**再**释放本守卫那份 `keep_alive_`。因此注册表 `erase` 销毁的 `keep_alive`
 * 永远不是最后一份，`~Device` 不可能发生在绑定表互斥锁内。成员声明顺序（守卫最后）
 * 只是让这条契约在源码上可读，并让设备在解绑之后才释放；即使顺序写错，`release()`
 * 的两步顺序仍然兜住锁内析构（见 `source_contract_test.cpp` 的变异核验结论）。
 *
 * ipc 与 ros 共用这一份实现：两处各写一遍正是 ros 侧漏写析构解绑的根源。
 */
class BindingGuard {
  public:
    /**
     * @brief 只记录键与设备强引用，不接触绑定表。
     * @param key 绑定表键（`Device*`）。
     * @param keep_alive 设备强引用的一份引用计数份额；为空则本守卫不保活也不登记。
     */
    BindingGuard(const void* key, std::shared_ptr<const void> keep_alive) noexcept
        : key_(key), keep_alive_(std::move(keep_alive)) {
    }

    BindingGuard(const BindingGuard&) = delete;
    BindingGuard& operator=(const BindingGuard&) = delete;
    BindingGuard(BindingGuard&&) = delete;
    BindingGuard& operator=(BindingGuard&&) = delete;

    /// @brief 未登记条目时什么都不做；已登记则先解绑再释放强引用（见类注释）。
    ~BindingGuard();

    /**
     * @brief 登记绑定表条目；失败返回 `kInvalidArgument` + `device already bound`。
     * @param name 设备诊断名（进错误信息与条目）。
     */
    Result<void> bind(std::string name);

    /// @brief 放弃对条目的归属；已登记时立即解绑并释放强引用。
    void release() noexcept;

  private:
    const void* key_;
    std::shared_ptr<const void> keep_alive_;
    bool bound_ = false;
};

/**
 * @brief 只读查询：`device` 当前是否仍在绑定表里登记着。
 *
 * 供契约测试观察「设备析构那一刻绑定表是否已放掉它」，因此**不加任何设备生命周期
 * 语义**。调用方需注意：若本函数在绑定表互斥锁已被持有的线程里被调用（即顺序契约
 * 被破坏、`~Device` 落在锁内），对非递归 `std::mutex` 二次加锁是未定义行为，实测
 * 表现是死锁或抛 `std::system_error`——这正是顺序回归可被观测到的形态。
 */
bool is_device_bound(const void* device) noexcept;

} // namespace detail
} // namespace diesel::platform::exchange

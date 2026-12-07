#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <unordered_map>

#include "livox/livox_api.hpp"

namespace diesel::platform::driver::livox::detail {

/// @brief 等待方检查应答的最大间隔；即「应答到达」到「等待方返回」的额外延迟上限。
///
/// 取值理由：25 ms 相对本进程的等待窗口（> 1 s，见 `kControlTimeout`）可忽略，
/// 又足够粗到不空转（40 次/秒的一次原子读，命中后只做一次 `try_lock`）。
inline constexpr std::chrono::milliseconds kStatePollInterval{25};

/**
 * @brief 一次异步控制命令的应答快照。
 *
 * 由 SDK 回调写入一次、此后只读；等待方拿到的是拷贝，不持有任何 SDK 指针。
 * `status` 是**有符号**的 SDK `livox_status`：SDK 用负值表达失败
 * （`kLivoxLidarStatusTimeout = -4`、`kLivoxLidarStatusSendFailed = -9`），
 * 不能用无符号类型承载，否则 `vendor_code` 会变成 4294967292 这类巨值。
 */
struct Response {
    /// @brief 是否收到了任何一次回调（成功、失败或 SDK 超时通知都算）。
    bool delivered = false;
    /// @brief SDK 层状态；0（`kAsyncControlSuccess`）才算送达成功。
    std::int32_t status = 0;
    /// @brief 雷达应答体里的业务码（可选）；本结构按有符号保存。
    std::int32_t vendor_code = 0;
    /// @brief 是否被雷达接受；口径由调用方回调决定（如 query 要求应答体非空）。
    bool ok = false;
    /// @brief query 命令的解析结果（可选）；只在 `ok` 为真时有意义。
    LidarInternalInfo info;
};

/**
 * @brief 一条命令在注册表里的共享状态。
 *
 * 堆分配，由 `AwaitRegistry` 与在途回调共同持有；等待方返回只放弃自己的句柄，
 * 本对象**不因此销毁**——这正是 issue #11 的修复点：SDK 的 `client_data`
 * 从不指向等待方的栈帧。
 *
 * 锁与唤醒的纪律：回调侧持 `mutex` 做几次字段赋值后释放，再 `notify_all()`（不持锁）；
 * 临界区里不分配、不打日志、不等待。等待方用 `wait_until(mutex, 谓词)` 只阻塞自己，
 * 因此回调线程不会被等待方阻塞——这正是 `decision.md`「回调里做最小工作」原则的落地方式。
 */
struct State {
    /// @brief 注册时分配的 token；永不为 0（0 保留为「无 token」）。
    std::uint64_t token = 0;
    /// @brief 等待方已发出命令；置位后才开始计超时窗口（避免把同步返回耗时算进去）。
    std::atomic<bool> issued{false};
    /// @brief 是否已收到回调；回调侧写、等待方读，并发布 `response` 的内容。
    std::atomic<bool> delivered{false};
    /// @brief 保护 `abandoned`、`response` 与 `delivered` 的写入，并用于唤醒等待方。
    std::mutex mutex;
    /// @brief 应答到达时唤醒唯一的等待方；回调用 `notify_all`（不持锁）。
    std::condition_variable cv;
    /// @brief 等待方已放弃（超时或 `uninit()`）；之后的回调只记迟到。
    bool abandoned = false;
    /// @brief 回调写入的应答。
    Response response;
};

/**
 * @brief token 的映射表：token → `State`，外加回收与迟到统计。
 *
 * **为什么不把 token 强转成指针**：`reinterpret_cast<void*>(token)` 的往返只对
 * 「本身就是地址的值」有保证，对任意整数是实现定义行为，且 ASan 在回调里读它
 * 可能报非法访问。这里改用进程级静态槽：token 是 `slots_` 的下标，SDK 拿到的
 * `client_data` 是 `&slots_[token]`——地址恒定可读、与等待方生命周期无关。
 *
 * **回收策略**：不做时间驱动的主动回收。`sweep()` 只回收 token 严格小于
 * 「当前最大已完成 token」的条目——SDK 的 16 位 seq 按 FIFO 判定命令超时
 * （`general_command_handler.cpp:786-810` 按 map 顺序取第一条到期命令），
 * 因此更早发出的命令不会晚于更新命令的迟到回调；配合 `token_now - kRetainTokens`
 * 下限保留，保证任何在途回调的 token 都还在表里。未被回收的条目在进程退出时
 * 随单例释放，内存量为「超时命令数 × 约 200 字节」，见 `docs/driver_livox.md` §3.3。
 *
 * **线程安全**：所有方法可在任意线程调用。
 */
class AwaitRegistry {
  public:
    /// @brief 已完成 token 之后额外保留的条目数（见类文档的回收条件）。
    static constexpr std::uint64_t kRetainTokens = 64;

    /// @brief 静态槽容量；同时是「同时未完成命令」的硬上限。
    static constexpr std::uint64_t kMaxTokens = 256;

    /// @brief 注册一条新命令；返回 nullptr 表示槽位耗尽（调用方按 SDK 错误处理）。
    std::shared_ptr<State> create();

    /// @brief 取一条命令的共享状态；不存在（已回收或未知）返回 nullptr。
    std::shared_ptr<State> find(std::uint64_t token);

    /// @brief 回调的**唯一**入口：按 token 投递应答；未知 token 只记迟到并返回。
    ///
    /// @param token 从 `client_data` 指向的槽里读出的 token 值。
    /// @param response 应答内容（由调用方回调按各自口径填好）。
    /// @return 应答是否被某条仍在等待的命令收下；false 表示迟到或未知。
    bool complete(std::uint64_t token, const Response& response);

    /// @brief 等待方放弃一条命令（超时或 `uninit()`）；之后到达的应答只记迟到。
    void abandon(std::shared_ptr<State> state);

    /// @brief 放弃全部未完成命令（`uninit()` 用）；返回受影响条数。
    std::size_t abandon_all();

    /// @brief 回收 token 已确定不会再被回调的条目（见类文档的回收条件）。
    void sweep();

    /// @brief 当前仍驻留的条目数；只用于测试断言。
    std::size_t live_count() const;

    /// @brief 累计迟到应答数（完成之后、放弃之后、未知 token）。
    std::uint64_t late_responses() const;

    /// @brief 累计已完成的命令数。
    std::uint64_t completed_count() const;

  private:
    mutable std::mutex mutex_;
    std::unordered_map<std::uint64_t, std::shared_ptr<State>> states_;
    std::uint64_t next_token_ = 1;
    std::uint64_t max_completed_token_ = 0;
    std::uint64_t completed_count_ = 0;
    std::uint64_t late_responses_ = 0;
};

/// @brief token 槽表：token 是下标，槽内是 token 值本身。
///
/// SDK 回调只读 `slot(token)` 这一个 `uint64`，地址恒定、内容写入后不变，
/// 与任何等待方的栈帧无关（见 `AwaitRegistry` 类文档）。
using TokenSlots = std::array<std::uint64_t, AwaitRegistry::kMaxTokens>;

/**
 * @brief 注册表与 token 槽表的进程级单例。
 *
 * 二者生命周期 = 进程寿命：等待方返回、`uninit()` 都不会销毁它们，
 * 因此在途/迟到回调解引用 `client_data` 永远是安全读。
 */
struct AwaitGlobals {
    AwaitRegistry registry;
    TokenSlots slots{};
};

/// @brief 取进程级单例（函数内静态，C++11 起线程安全且只初始化一次）。
AwaitGlobals& await_globals();

/// @brief 取 token 对应的 `client_data` 槽；token 越界返回 nullptr。
std::uint64_t* token_slot(std::uint64_t token);

/// @brief 从 SDK 回调拿到的 `client_data` 反查 token；非本表指针返回 0（视为未知）。
std::uint64_t token_from_client_data(void* client_data);

/**
 * @brief 等待一次异步控制命令的应答。
 *
 * 用法固定为三步，顺序不能变：
 * 1. `ControlWaiter waiter;`（等待方任意线程，可放在栈上）；
 * 2. `issue(回调, waiter.client_data())`，把 `client_data()` 交给 SDK 并检查同步返回码；
 * 3. `result()` 阻塞到应答或超时，返回一份结果拷贝。
 *
 * 本对象析构**不表示命令结束**：注册表仍持有一份 `State`，迟到回调只会被记成迟到。
 * 同一个对象不可并发使用（`result()` 只能从一个线程调用）。
 */
class ControlWaiter {
  public:
    /// @brief 默认构造即向注册表登记一条新命令（token 分配失败时 `valid()` 为 false）。
    ControlWaiter();

    /// @brief 不允许拷贝；移动会把状态移交。
    ControlWaiter(const ControlWaiter&) = delete;
    ControlWaiter& operator=(const ControlWaiter&) = delete;
    ControlWaiter(ControlWaiter&& other) noexcept;
    ControlWaiter& operator=(ControlWaiter&& other) noexcept;
    ~ControlWaiter() = default;

    /// @brief token 是否分配成功。
    bool valid() const noexcept {
        return state_ != nullptr;
    }

    /// @brief 本条命令的 token；无效时为 0。
    std::uint64_t token() const noexcept {
        return state_ != nullptr ? state_->token : 0;
    }

    /// @brief 交给 SDK 的 `client_data`（指向静态槽，永不悬垂）。
    void* client_data() const noexcept;

    /// @brief 等待应答；`timeout` 从本函数进入时开始计（早于 `issue()` 的极短同步段）。
    ///
    /// 返回后注册表仍持有 `State`，迟到回调不会触碰任何已销毁对象。
    ///
    /// @param timeout 等待上限；调用方传入 `kControlTimeout` 或测试用的短值。
    /// @return `delivered=false` 表示超时未收到任何回调；否则是回调写入的结果。
    Response result(std::chrono::milliseconds timeout);

    /// @brief 立即放弃等待（`uninit()` 会替所有等待方调用）；幂等。
    void abandon();

  private:
    std::shared_ptr<State> state_;
};

} // namespace diesel::platform::driver::livox::detail

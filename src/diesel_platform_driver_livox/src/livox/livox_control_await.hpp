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
    /// @brief 注册时分配的 token（静态槽下标）；永不为 0（0 保留为「无 token」）。
    std::uint64_t token = 0;
    /// @brief 该 token 槽的代次号：同一个 token 每被复用一次就加一，从 1 起。
    ///
    /// 迟到回调用它区分「本次命令」与「同槽位的上一条命令」，见 `AwaitRegistry` 类文档。
    std::uint64_t generation = 0;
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
    /// @brief 完成序号（完成或放弃时由注册表写下，0 表示尚未定论）；`sweep()` 的回收尺子。
    std::uint64_t completed_at = 0;
};

/// @brief 同时在途命令的硬上限（`AwaitRegistry::kMaxTokens`）；静态槽表的长度。
///
/// 单条约 200 字节，占用上限约 256 × 200 B ≈ 50 KiB，随进程常驻。
inline constexpr std::uint64_t kMaxTokenSlots = 256;

/// @brief 每个 token 槽当前代次的镜像（下标 = token），跨 sweep 保留，故代次不会回绕。
using TokenGenerations = std::array<std::uint64_t, kMaxTokenSlots>;

/**
 * @brief token 的映射表：token → `State`，外加回收、复用与迟到统计。
 *
 * **为什么不把 token 强转成指针**：`reinterpret_cast<void*>(token)` 对任意整数是
 * 实现定义行为（只有原本就是地址的值才保证往返），ASan 在回调里把它当指针读还可能
 * 报非法访问。这里用进程级静态槽：token 是 `slots_` 的下标，SDK 拿到的 `client_data`
 * 是 `&slots_[token]`——地址恒定可读、与等待方生命周期无关；槽里存的是
 * `(generation << 32) | token`，回调只读这一个整数。
 *
 * **容量语义 = 同时在途上限**：token 号在「`states_` 里已没有 `State`」的槽位中按
 * 从小到大复用，用尽 `kMaxTokens` 个槽才拒绝新命令。进程累计命令数不受限
 * （Issue #11 返工前的实现是单调递增计数器，累计第 256 条命令起永久失败）。
 *
 * **复用为什么不会让旧 token 的迟到回调误投到新命令**：`slots_` 在创建一条命令时写入
 * `(generation, token)` 并**不再改动**，所以 SDK 手里那份 `client_data` 永远读到它当初
 * 登记时的代次。投递时把「回调读出的代次」与「注册表里该 token 当前 `State` 的代次」
 * 逐位比对，不一致即记迟到。要劫持新命令，迟到回调必须读到新命令的代次，而那要求
 * 新命令创建时覆盖了旧命令的槽——但在途期间旧命令的 `State` 仍在 `states_` 里，槽位
 * 不会被选中复用；槽位一旦被复用，旧命令的 `State` 必然已从 `states_` 中移除，任何
 * 迟到的旧命令回调都会因代次不符被拒绝。这正是 C++ 内存模型把已释放再重用的
 * 堆地址命名为「新对象」的那条规则，只是这里用一个显式整数表达，不依赖 UB 的
 * 未定义行为边界。
 *
 * **槽位何时可复用**：只在 `sweep()` 把该 token 的条目从 `states_` 移除之后。SDK 对
 * 每条命令最多回调一次（`sdk_core/command_handler/general_command_handler.cpp:154-172`
 * 收到 ACK 后 `commands_.erase(seq)`；`:786-809` 判定超时的命令在收集时就 `erase`
 * ——两者都发生在投递回调**之前**，且都在命令 IO 线程上串行执行），`uninit()` 又在
 * `LivoxLidarSdkUninit()` 之前调用 `abandon_all()`。因此 `sweep()` 移除的条目不可能再有
 * 第二次回调；即便还悬着一次，代次比对也会把它挡成迟到。
 *
 * **回收条件**：`sweep()` 只移除「在途命令已经全部完事（没有未完成条目）且完成序号
 * 早于 `completed_seq_ - kRetainTokens`」的条目（判据是完成序号，不是 token 号——
 * token 会被复用，拿它做量纲在复用之后完全失真）。槽位将满时保留窗口收缩到
 * `kRetainTokensUnderPressure`，由 `create()` 自愈式触发一次回收，保证命令不会因为
 * 诊断记录而注册失败；`abandon_all()` 结束时也回收。这里**不依赖 SDK 的投递顺序**：
 * 实测源码里超时队列按 seq 排序、按各自到期时间整体筛选，且 `AddCommand` 调用点不在
 * `commands_mutex_` 保护下，因此迟到通知**可能乱序**。安全性的真正来源是「等待方放弃
 * 后 `State` 仍存活、只有已确定没有后续回调的条目才被移除」这条约束本身。
 *
 * **线程安全**：所有方法可在任意线程调用。
 */
class AwaitRegistry {
  public:
    /// @brief 已完成条目后额外保留的诊断窗口（见类文档的回收条件）。
    static constexpr std::uint64_t kRetainTokens = 64;

    /// @brief 槽位将满时收缩到的诊断窗口：必须先让出空间，命令不能因为诊断记录而失败。
    static constexpr std::uint64_t kRetainTokensUnderPressure = 8;

    /// @brief 静态槽容量；同时是「同时在途命令」的硬上限（不是累计上限）。
    static constexpr std::uint64_t kMaxTokens = kMaxTokenSlots;

    /// @brief 注册一条新命令；返回 nullptr 表示同时在途命令达到 `kMaxTokens`。
    ///
    /// 优先复用「`states_` 里没有 `State`」的最小 token 号并递增其代次。
    std::shared_ptr<State> create();

    /// @brief 取一条命令的共享状态；不存在（已回收或未知）返回 nullptr。
    std::shared_ptr<State> find(std::uint64_t token);

    /// @brief 回调的**唯一**入口：按 token 与代次投递应答；未知代次只记迟到并返回。
    ///
    /// @param token 从 `client_data` 指向的槽里读出的 token 值。
    /// @param generation 从同一个槽里读出的代次号（`kNoGeneration` 表示槽内容不完整）。
    /// @param response 应答内容（由调用方回调按各自口径填好）。
    /// @return 应答是否被某条仍在等待的命令收下；false 表示迟到、被放弃或代次不符。
    bool complete(std::uint64_t token, std::uint64_t generation, const Response& response);

    /// @brief 同时仍在 `states_` 里的命令数；只用于测试断言。
    std::size_t in_flight_count() const;

    /// @brief 指定 token 当前的代次号；该 token 没有 `State` 时返回 0。只用于测试断言。
    std::uint64_t generation_of(std::uint64_t token) const;

    /// @brief 本进程分配过的代次号总数；只用于测试断言（复用是否真的发生）。
    std::uint64_t generations_allocated() const;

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
    /// @brief 未完成条目数；调用方已持有 `mutex_`。
    std::size_t in_flight_count_locked() const;

    /// @brief 回收实现；调用方已持有 `mutex_`。`retain` 是保留的诊断窗口条数。
    void sweep_locked(std::uint64_t retain);

    /// @brief 放弃一条命令并记上完成序号（见 `.cpp` 的说明）。
    void mark_abandoned(std::shared_ptr<State> state);

    mutable std::mutex mutex_;
    std::unordered_map<std::uint64_t, std::shared_ptr<State>> states_;
    /// @brief 每个 token 槽的当前代次（下标 = token；含已回收的槽，故不会回绕）。
    TokenGenerations generations_{};
    std::uint64_t completed_seq_ = 0;
    std::uint64_t completed_count_ = 0;
    std::uint64_t late_responses_ = 0;
    std::uint64_t generations_allocated_ = 0;
};

/// @brief 槽内容里「没有代次」的哨兵值（`generation << 32 | token` 永远到不了 32 位上限）。
inline constexpr std::uint64_t kNoGeneration = 0xFFFF'FFFFull;

/// @brief token 槽表：token 是下标，槽内是 `(generation << 32) | token`。
///
/// SDK 回调只读这一个 `uint64`，地址恒定、内容在命令创建时写入后不再变动，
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

/// @brief 把 `(generation << 32) | token` 编码进槽值。
std::uint64_t encode_token(std::uint64_t token, std::uint64_t generation);

/// @brief 从 SDK 回调拿到的 `client_data` 反查 token；非本表指针返回 0（视为未知）。
///
/// 读到的槽值里 token 部分恒不为 0，因此 0 只表示「不是本表的槽」。
std::uint64_t token_from_client_data(void* client_data);

/// @brief 从 SDK 回调拿到的 `client_data` 反查代次；非本表指针返回 `kNoGeneration`。
std::uint64_t generation_from_client_data(void* client_data);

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
    /// @brief 默认构造即向注册表登记一条新命令（同时在途命令打满时 `valid()` 为 false）。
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

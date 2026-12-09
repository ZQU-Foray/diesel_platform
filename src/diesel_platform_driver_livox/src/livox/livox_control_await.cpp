#include "livox/livox_control_await.hpp"

#include <chrono>
#include <string>

namespace diesel::platform::driver::livox::detail {

std::shared_ptr<State> AwaitRegistry::create() {
    std::lock_guard<std::mutex> lock(mutex_);
    // 槽位紧张时先自愈式回收一次：回收必须由注册表自己触发，不能指望调用方
    // 一定走 `result()`（`uninit()` 的 `abandon_all()` 路径、用完即弃的调用方都不会）。
    if (in_flight_count_locked() == 0 && states_.size() + 1 >= kMaxTokens) {
        sweep_locked(kRetainTokensUnderPressure);
    }
    // token 号从 1 开始（0 保留为「无 token」），取第一个「states_ 里没有 State」的号：
    // 只有这样的槽位才可能已经 sweep 完毕、不会再有本代次的回调。
    std::uint64_t token = 1;
    while (token < static_cast<std::uint64_t>(kMaxTokens) && states_.count(token) != 0) {
        ++token;
    }
    if (token >= static_cast<std::uint64_t>(kMaxTokens)) {
        // 同时在途命令打满：调用方必须先检查 valid()，绝不把 0 当 token 交出去。
        return nullptr;
    }
    // 槽值只有高 32 位放得下代次；同一槽累计复用 2^32 次才会回绕，实际不可达。
    static_assert(sizeof(State::generation) == sizeof(std::uint32_t),
                  "代次必须刚好放得进 encode_token 的高 32 位");
    const std::uint32_t generation = ++generations_[static_cast<std::size_t>(token)];
    auto state = std::make_shared<State>();
    state->token = token;
    state->generation = generation;
    states_.emplace(token, state);
    ++generations_allocated_;
    // 槽值立刻写好并在本条命令的整个生命周期里保持不变：SDK 手里的 client_data
    // 读到的是「登记时的代次」；槽位被复用后旧回调读到的仍是旧代次，投递时会被
    // `complete()` 的代次比对拦下（纵深防御，见类文档）。
    if (std::uint64_t* slot = token_slot(token)) {
        *slot = encode_token(token, generation);
    }
    return state;
}

std::shared_ptr<State> AwaitRegistry::find(std::uint64_t token) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = states_.find(token);
    return it == states_.end() ? nullptr : it->second;
}

bool AwaitRegistry::complete(std::uint64_t token, std::uint64_t generation,
                             const Response& response) {
    std::shared_ptr<State> state;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = states_.find(token);
        // 代次必须逐位相符：槽被复用后，上一条命令的迟到回调带着的是旧代次，
        // 在这里被拦下，绝不可能投到新命令上。
        if (it == states_.end() || generation == kNoGeneration ||
            it->second->generation != generation) {
            // 已回收、未知 token 或旧代次：只记迟到，绝不解引用任何外部指针。
            ++late_responses_;
            return false;
        }
        state = it->second;
    }

    {
        std::lock_guard<std::mutex> lock(state->mutex);
        if (state->abandoned || state->delivered.load(std::memory_order_acquire)) {
            // `complete()` 幂等：已完成的 token 再回调一次只记迟到，不覆盖结果。
            std::lock_guard<std::mutex> registry_lock(mutex_);
            ++late_responses_;
            return false;
        }
        state->response = response;
        state->response.delivered = true;
    }
    // 先写内容再置标志：等待方只会在看到 `delivered` 之后才读 `response`。
    state->delivered.store(true, std::memory_order_release);
    state->cv.notify_all();

    std::lock_guard<std::mutex> lock(mutex_);
    ++completed_count_;
    state->completed_at = ++completed_seq_;
    return true;
}

void AwaitRegistry::abandon(std::shared_ptr<State> state) {
    mark_abandoned(std::move(state));
}

std::size_t AwaitRegistry::abandon_all() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::size_t affected = 0;
    for (const auto& entry : states_) {
        std::lock_guard<std::mutex> state_lock(entry.second->mutex);
        if (entry.second->delivered.load(std::memory_order_acquire)) {
            continue;
        }
        entry.second->abandoned = true;
        if (entry.second->completed_at == 0) {
            entry.second->completed_at = ++completed_seq_;
        }
        ++affected;
    }
    // `uninit()` 之后这一批命令都已定论，顺手回收，避免槽位残留到下一次 SDK 初始化。
    sweep_locked(kRetainTokensUnderPressure);
    return affected;
}

/// @brief 放弃一条命令并记账。
///
/// 放弃视同完成：结果已定（失败），此后只可能收到迟到应答。必须记上完成序号，
/// `sweep()` 才能按同一把尺子回收它——否则被放弃的条目会永久占槽，
/// 重试路径上「超时 + 放弃」几条就会把 256 个槽吃光（Issue #11 返工缺陷 #1）。
///
/// 锁顺序固定为「注册表锁 → State 锁」，与 `complete()` 一致，不会互相等待。
void AwaitRegistry::mark_abandoned(std::shared_ptr<State> state) {
    if (state == nullptr) {
        return;
    }
    std::lock_guard<std::mutex> registry_lock(mutex_);
    std::lock_guard<std::mutex> state_lock(state->mutex);
    if (state->delivered.load(std::memory_order_acquire)) {
        return;
    }
    state->abandoned = true;
    if (state->completed_at == 0) {
        state->completed_at = ++completed_seq_;
    }
}

void AwaitRegistry::sweep() {
    std::lock_guard<std::mutex> lock(mutex_);
    sweep_locked(kRetainTokens);
}

void AwaitRegistry::sweep_locked(std::uint64_t retain) {
    const std::uint64_t retain_tokens = retain;
    // 判据是**完成序号** `completed_at`（单调递增），不是 token 号——token 会被复用，
    // 拿 token 号做量纲在复用之后完全失真。
    //
    // 两条前置条件，缺一不可：
    // 1. 没有在途命令。SDK 的超时通知可能乱序（类文档），「号小的一定更早收完」不成立，
    //    只有全部定论时谈得上「已确定不会再回调」；
    // 2. 已完成的条目多于保留窗口。保留的是**最近 kRetainTokens 条完成记录**（诊断用），
    //    不是「最近 kRetainTokens 条命令」——否则进程刚起来只发过几条失败命令时永远不回收，
    //    槽位会被永久占住，这正是 Issue #11 返工缺陷 #1 的残留形态。
    if (in_flight_count_locked() != 0) {
        return;
    }
    if (completed_seq_ <= retain_tokens) {
        return;
    }
    const std::uint64_t cutoff = completed_seq_ - retain_tokens;
    for (auto it = states_.begin(); it != states_.end();) {
        if (it->second->completed_at != 0 && it->second->completed_at <= cutoff) {
            // 移除只影响注册表占用的内存，不影响任何等待方：它们的 `State` 由自己的
            // 句柄或已完成的快照保活；移除之后同号 token 的迟到回调会因代次不符记成迟到。
            it = states_.erase(it);
        } else {
            ++it;
        }
    }
}

std::size_t AwaitRegistry::in_flight_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return in_flight_count_locked();
}

std::size_t AwaitRegistry::in_flight_count_locked() const {
    std::size_t count = 0;
    for (const auto& entry : states_) {
        if (!entry.second->delivered.load(std::memory_order_acquire) && !entry.second->abandoned) {
            ++count;
        }
    }
    return count;
}

std::uint32_t AwaitRegistry::generation_of(std::uint64_t token) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = states_.find(token);
    return it == states_.end() ? 0 : it->second->generation;
}

std::uint64_t AwaitRegistry::generations_allocated() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return generations_allocated_;
}

std::size_t AwaitRegistry::live_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return states_.size();
}

std::uint64_t AwaitRegistry::late_responses() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return late_responses_;
}

std::uint64_t AwaitRegistry::completed_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return completed_count_;
}

AwaitGlobals& await_globals() {
    static AwaitGlobals globals;
    return globals;
}

std::uint64_t* token_slot(std::uint64_t token) {
    TokenSlots& slots = await_globals().slots;
    if (token == 0 || token >= static_cast<std::uint64_t>(slots.size())) {
        return nullptr;
    }
    return &slots[static_cast<std::size_t>(token)];
}

std::uint64_t encode_token(std::uint64_t token, std::uint64_t generation) {
    return (generation << 32) | (token & 0xFFFF'FFFFull);
}

std::uint64_t token_from_client_data(void* client_data) {
    TokenSlots& slots = await_globals().slots;
    const auto* cursor = static_cast<const std::uint64_t*>(client_data);
    if (cursor == nullptr) {
        return 0;
    }
    if (cursor < slots.data() || cursor >= slots.data() + slots.size()) {
        return 0;
    }
    return *cursor & 0xFFFF'FFFFull;
}

std::uint64_t generation_from_client_data(void* client_data) {
    TokenSlots& slots = await_globals().slots;
    const auto* cursor = static_cast<const std::uint64_t*>(client_data);
    if (cursor == nullptr) {
        return kNoGeneration;
    }
    if (cursor < slots.data() || cursor >= slots.data() + slots.size()) {
        return kNoGeneration;
    }
    return *cursor >> 32;
}

ControlWaiter::ControlWaiter() : state_(await_globals().registry.create()) {
}

ControlWaiter::ControlWaiter(ControlWaiter&& other) noexcept : state_(std::move(other.state_)) {
    other.state_.reset();
}

ControlWaiter& ControlWaiter::operator=(ControlWaiter&& other) noexcept {
    if (this != &other) {
        abandon();
        state_ = std::move(other.state_);
        other.state_.reset();
    }
    return *this;
}

void* ControlWaiter::client_data() const noexcept {
    if (state_ == nullptr) {
        return nullptr;
    }
    // 槽值已在 create() 里写好且本条命令期间不再改动；这里只取地址，不重写，
    // 以免把旧命令的迟到回调改写成本条命令的代次。
    return token_slot(state_->token);
}

Response ControlWaiter::result(std::chrono::milliseconds timeout) {
    if (state_ == nullptr) {
        return Response{};
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    {
        std::unique_lock<std::mutex> lock(state_->mutex);
        // 谓词同时看 `delivered`（有应答了）与 `abandoned`（`abandon()`/`uninit()` 已
        // 放弃这条命令）：放弃通知必须能唤醒等待方，否则它会干等到超时。超时窗口从
        // 进入本函数时开始计。`wait_until` 只阻塞本线程，回调从不被它阻塞。
        state_->cv.wait_until(lock, deadline, [this] {
            return state_->delivered.load(std::memory_order_acquire) || state_->abandoned;
        });
    }
    if (!state_->delivered.load(std::memory_order_acquire)) {
        // 超时或被放弃：之后的应答只记迟到。`mark_abandoned` 同时记完成序号，
        // 保证这条失败的命令能被 `sweep()` 回收、槽位可复用。
        await_globals().registry.abandon(state_);
    }

    Response snapshot;
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        snapshot = state_->response;
    }
    snapshot.delivered = state_->delivered.load(std::memory_order_acquire);
    await_globals().registry.sweep();
    return snapshot;
}

void ControlWaiter::abandon() {
    if (state_ == nullptr) {
        return;
    }
    await_globals().registry.abandon(state_);
}

} // namespace diesel::platform::driver::livox::detail

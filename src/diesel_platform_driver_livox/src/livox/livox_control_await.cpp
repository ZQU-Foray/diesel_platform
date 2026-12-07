#include "livox/livox_control_await.hpp"

#include <chrono>
#include <string>

namespace diesel::platform::driver::livox::detail {

std::shared_ptr<State> AwaitRegistry::create() {
    std::shared_ptr<State> state;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (next_token_ >= static_cast<std::uint64_t>(kMaxTokens)) {
            // 槽位耗尽：调用方按 SDK 错误处理，绝不把 0 当 token 交出去。
            return nullptr;
        }
        state = std::make_shared<State>();
        state->token = next_token_++;
        states_.emplace(state->token, state);
    }
    return state;
}

std::shared_ptr<State> AwaitRegistry::find(std::uint64_t token) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = states_.find(token);
    return it == states_.end() ? nullptr : it->second;
}

bool AwaitRegistry::complete(std::uint64_t token, const Response& response) {
    std::shared_ptr<State> state;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = states_.find(token);
        if (it == states_.end()) {
            // 已回收或未知 token：只记迟到，绝不解引用任何外部指针。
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
    if (token > max_completed_token_) {
        max_completed_token_ = token;
    }
    return true;
}

void AwaitRegistry::abandon(std::shared_ptr<State> state) {
    if (state == nullptr) {
        return;
    }
    std::lock_guard<std::mutex> lock(state->mutex);
    if (!state->delivered.load(std::memory_order_acquire)) {
        state->abandoned = true;
    }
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
        ++affected;
    }
    return affected;
}

void AwaitRegistry::sweep() {
    std::lock_guard<std::mutex> lock(mutex_);
    // 只回收 token 严格小于 `max_completed_token_ - kRetainTokens` 的条目：
    // 更早命令的迟到回调不会晚于更新命令（SDK 按 FIFO 判定超时），且保留一段余量。
    if (max_completed_token_ <= kRetainTokens) {
        return;
    }
    const std::uint64_t cutoff = max_completed_token_ - kRetainTokens;
    for (auto it = states_.begin(); it != states_.end();) {
        if (it->first < cutoff) {
            it = states_.erase(it);
        } else {
            ++it;
        }
    }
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

std::uint64_t token_from_client_data(void* client_data) {
    TokenSlots& slots = await_globals().slots;
    const auto* cursor = static_cast<const std::uint64_t*>(client_data);
    if (cursor == nullptr) {
        return 0;
    }
    if (cursor < slots.data() || cursor >= slots.data() + slots.size()) {
        return 0;
    }
    return *cursor;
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
    std::uint64_t* slot = token_slot(state_->token);
    if (slot != nullptr) {
        *slot = state_->token;
    }
    return slot;
}

Response ControlWaiter::result(std::chrono::milliseconds timeout) {
    if (state_ == nullptr) {
        return Response{};
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    {
        std::unique_lock<std::mutex> lock(state_->mutex);
        // 谓词同时看 `delivered`（有应答了）与 `abandoned`（`abandon()`/`uninit()` 已
        // 放弃这条命令）：`abandoned` 必须先于 `issued` 的置位被检查，否则放弃通知到达
        // 之后等待方仍会干等到超时。`wait_until` 只阻塞本线程，回调从不被它阻塞。
        state_->cv.wait_until(lock, deadline, [this] {
            return state_->delivered.load(std::memory_order_acquire) || state_->abandoned;
        });
        if (!state_->delivered.load(std::memory_order_acquire)) {
            // 超时或被放弃：之后的应答只记迟到。持锁置位保证与回调写入互斥。
            state_->abandoned = true;
        }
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

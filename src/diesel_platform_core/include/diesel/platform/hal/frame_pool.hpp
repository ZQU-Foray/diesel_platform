#pragma once

#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

#include "diesel/platform/hal/frame_lease.hpp"

namespace diesel::platform::hal {

/**
 * @brief 固定容量帧池，带最新帧邮箱。
 *
 * 线程模型：
 * - **一个写入者**（取流/解析线程）调用 `try_acquire_writer()`；
 * - **一个读取者**（消费者线程）调用 `try_acquire_latest()`；
 * - 读写路径均不加锁、不分配内存；
 * - 消费者慢时，新发布帧会替换旧的最新帧并累计 `dropped()`；被替换的旧帧
 *   无论当时是否已被读者租住（`kReading`），一律计入 `dropped()`；
 * - 槽位耗尽时 `try_acquire_writer()` 返回空并累计 `no_slot()`。
 *
 * 生命周期：
 * - 必须通过 `std::make_shared<FramePool<T>>(...)` 创建；
 * - `FrameLease` 的 deleter 持有帧池的 `shared_ptr`，因此租约可以晚于
 *   设备/帧池所有者销毁；
 * - 池未被 `shared_ptr` 持有时调用 `try_acquire_latest()` 返回空租约，
 *   不抛 `bad_weak_ptr`（Debug 构建用断言报告该误用）。
 */
template <typename T> class FramePool : public std::enable_shared_from_this<FramePool<T>> {
  public:
    /**
     * @brief 写入者句柄。
     *
     * 析构时若未 `publish()`，槽位自动归还。
     */
    class Writer {
      public:
        Writer(FramePool* pool, std::size_t index) noexcept : pool_(pool), index_(index) {
        }

        ~Writer() {
            release_if_unpublished();
        }

        Writer(Writer&& other) noexcept
            : pool_(other.pool_), index_(other.index_), published_(other.published_) {
            other.pool_ = nullptr;
            other.published_ = true;
        }

        Writer& operator=(Writer&& other) noexcept {
            if (this != &other) {
                release_if_unpublished();
                pool_ = other.pool_;
                index_ = other.index_;
                published_ = other.published_;
                other.pool_ = nullptr;
                other.published_ = true;
            }
            return *this;
        }

        Writer(const Writer&) = delete;
        Writer& operator=(const Writer&) = delete;

        /// @brief 可写的帧元数据。
        T& frame() noexcept {
            return pool_->slots_[index_].frame;
        }

        /// @brief 可写的原始载荷缓冲。
        std::uint8_t* data() noexcept {
            return pool_->slots_[index_].payload.get();
        }

        /// @brief 载荷缓冲字节数。
        std::size_t payload_size() const noexcept {
            return pool_->payload_size_;
        }

        /// @brief 发布到最新帧邮箱；重复调用无效果。
        void publish() noexcept {
            if (pool_ == nullptr || published_) {
                return;
            }
            pool_->publish(index_);
            published_ = true;
        }

      private:
        void release_if_unpublished() noexcept {
            if (pool_ != nullptr && !published_) {
                pool_->release_writer(index_);
            }
            pool_ = nullptr;
        }

        FramePool* pool_ = nullptr;
        std::size_t index_ = 0;
        bool published_ = false;
    };

    /**
     * @brief 构造帧池。
     *
     * 参数在构造期校验：这两个都是配置错误，检出得越早越便宜，
     * 且运行期没有安全方式回退（`slot_count == 0` 会让
     * `try_acquire_writer()` 的环形下标计算除以零，`payload_size == 0`
     * 只会静默产出零长帧）。
     *
     * @param slot_count 槽位数量，必须大于 0。
     * @param payload_size 每个槽位的载荷字节数，必须大于 0。
     * @throws std::invalid_argument `slot_count` 或 `payload_size` 为 0（消息带参数名与实际值）。
     */
    FramePool(std::size_t slot_count, std::size_t payload_size)
        : slot_count_(slot_count), payload_size_(payload_size),
          slots_(std::make_unique<Slot[]>(validate_slot_count(slot_count))) {
        for (std::size_t index = 0; index < slot_count_; ++index) {
            slots_[index].state.store(State::kFree, std::memory_order_relaxed);
            slots_[index].payload = std::make_unique<std::uint8_t[]>(validate_payload_size(
                payload_size));
        }
    }

    FramePool(const FramePool&) = delete;
    FramePool& operator=(const FramePool&) = delete;

    /// @brief 获取一个写入者；无空闲槽时返回空。
    std::optional<Writer> try_acquire_writer() noexcept {
        for (std::size_t index = 0; index < slot_count_; ++index) {
            State expected = State::kFree;
            if (slots_[index].state.compare_exchange_strong(expected, State::kWriting,
                                                            std::memory_order_acq_rel)) {
                slots_[index].frame = T{};
                return Writer(this, index);
            }
        }

        no_slot_.fetch_add(1, std::memory_order_relaxed);
        return std::nullopt;
    }

    /// @brief 获取最新已发布帧；没有可读帧时返回空租约。
    ///
    /// @note `noexcept` 边界：要求帧池由 `std::shared_ptr` 持有（见类文档）。
    ///       违反该约定时返回空租约，不抛 `bad_weak_ptr` 触发 `std::terminate`；
    ///       Debug 构建用断言中止以暴露误用。
    FrameLease<T> try_acquire_latest() noexcept {
        // 先取弱自引用：失败时槽位状态未被改动，不会把帧永久留在 kReading。
        std::shared_ptr<FramePool> self = this->weak_from_this().lock();
        assert(self != nullptr && "FramePool must be owned by std::shared_ptr");
        if (self == nullptr) {
            return FrameLease<T>();
        }

        const std::size_t index = latest_.load(std::memory_order_acquire);
        if (index == kNone) {
            return FrameLease<T>();
        }

        Slot& slot = slots_[index];
        State expected = State::kPublished;
        if (!slot.state.compare_exchange_strong(expected, State::kReading,
                                                std::memory_order_acq_rel)) {
            return FrameLease<T>();
        }

        std::shared_ptr<const T> frame(&slot.frame, [pool = std::move(self), index](const T*) {
            pool->slots_[index].state.store(State::kFree, std::memory_order_release);
        });
        return FrameLease<T>(std::move(frame));
    }

    std::size_t slot_count() const noexcept {
        return slot_count_;
    }

    std::size_t payload_size() const noexcept {
        return payload_size_;
    }

    /// @brief 被新帧替换而丢弃的已发布帧数。
    ///
    /// 被替换的旧帧无论当时是否已被读者租住（`kReading`），都计入本计数：
    /// 该帧已从邮箱中永久移除，消费者不会再拿到它。
    std::uint64_t dropped() const noexcept {
        return dropped_.load(std::memory_order_relaxed);
    }

    /// @brief 因无空闲槽而失败的写入请求数。
    std::uint64_t no_slot() const noexcept {
        return no_slot_.load(std::memory_order_relaxed);
    }

  private:
    enum class State : std::uint8_t {
        kFree,
        kWriting,
        kPublished,
        kReading,
    };

    struct Slot {
        std::atomic<State> state{State::kFree};
        T frame{};
        std::unique_ptr<std::uint8_t[]> payload;
    };

    static constexpr std::size_t kNone = static_cast<std::size_t>(-1);

    static std::size_t validate_slot_count(std::size_t slot_count) {
        if (slot_count == 0) {
            throw std::invalid_argument("FramePool slot_count must be greater than zero, got 0");
        }
        return slot_count;
    }

    static std::size_t validate_payload_size(std::size_t payload_size) {
        if (payload_size == 0) {
            throw std::invalid_argument(
                "FramePool payload_size must be greater than zero, got 0");
        }
        return payload_size;
    }

    void release_writer(std::size_t index) noexcept {
        slots_[index].state.store(State::kFree, std::memory_order_release);
    }

    void publish(std::size_t index) noexcept {
        slots_[index].state.store(State::kPublished, std::memory_order_release);

        const std::size_t previous = latest_.exchange(index, std::memory_order_acq_rel);
        if (previous == kNone || previous == index) {
            return;
        }

        // 被替换的旧帧一律计为丢弃：无论它当时仍处于 kPublished（可回收槽位）
        // 还是已被读者租住（kReading，由租约释放时回收），对消费者而言都是
        // 「永远看不到这一帧」。旧实现只在 kPublished -> kFree 成功时计数，
        // 读者读得越慢漏计越多，现场丢帧率系统性偏低。
        dropped_.fetch_add(1, std::memory_order_relaxed);

        // 回收 kPublished 的旧槽；kReading 的槽由租约 deleter 归还（见
        // try_acquire_latest 的 deleter），CAS 失败是正常路径。
        State expected = State::kPublished;
        (void)slots_[previous].state.compare_exchange_strong(expected, State::kFree,
                                                             std::memory_order_acq_rel);
    }

    std::size_t slot_count_;
    std::size_t payload_size_;
    std::unique_ptr<Slot[]> slots_;

    alignas(64) std::atomic<std::size_t> latest_{kNone};
    alignas(64) std::atomic<std::uint64_t> dropped_{0};
    alignas(64) std::atomic<std::uint64_t> no_slot_{0};
};

} // namespace diesel::platform::hal

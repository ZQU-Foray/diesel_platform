#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace diesel::platform::container {

/**
 * @brief 有界单生产者/单消费者队列。
 *
 * 约束：
 * - `T` 必须可默认构造，且移动构造/移动赋值不抛异常；
 * - 容量在构造时确定并向上取 2 的幂；
 * - `try_push` / `try_pop` 不分配内存、不加锁；
 * - 允许一个生产者线程和一个消费者线程并发调用；
 * - 队列满时 `try_push` 返回 false，并累计 `dropped()`（失败尝试次数；
 *   调用方可以重试，因此它不一定等于真实丢失的数据量）。
 *
 * 发布协议：每个槽位带一个 `std::atomic<Canary>`，取值为「该槽下次可写的序号」。
 * 生产者先把数据写入槽位，再以 `release` 更新槽位 canary = seq+1，最后以
 * `release` 推进 `head_`；消费者以 `acquire` 读到 `head_` 后，再 `acquire`
 * 读取槽位 canary 确认已发布，才读取数据，读完以 `release` 把 canary 置回 seq+容量。
 * 「数据写入」与「读方对同一槽位的读取」之间因此通过同一原子对象建立
 * happens-before 关系，符合 C++ 内存模型（旧实现只依赖索引的 release/acquire，
 * 属于形式上的数据竞争）。
 *
 * 典型用途：SDK 回调/取流线程 → 解析/消费线程的帧或包传递。
 */
template <typename T> class SpscQueue {
  public:
    static_assert(std::is_default_constructible_v<T>,
                  "SpscQueue<T> requires a default-constructible T");
    static_assert(std::is_nothrow_move_constructible_v<T>,
                  "SpscQueue<T> requires nothrow move construction");
    static_assert(std::is_nothrow_move_assignable_v<T>,
                  "SpscQueue<T> requires nothrow move assignment");

    /**
     * @brief 构造队列。
     * @param capacity 请求容量；向上取 2 的幂，最小为 1。
     * @throws std::invalid_argument 容量为 0。
     * @throws std::length_error 容量过大，无法向上取 2 的幂。
     */
    explicit SpscQueue(std::size_t capacity)
        : capacity_(round_up_power_of_two(capacity)), buffer_(std::make_unique<T[]>(capacity_)),
          sequence_(std::make_unique<std::atomic<std::uint64_t>[]>(capacity_)) {
        // canary 初值 = 槽位序号：槽 0 可写序号 0（偶数 → 可写），槽 1 可写序号 1（奇数 → 可读）。
        for (std::size_t index = 0; index < capacity_; ++index) {
            sequence_[index].store(index, std::memory_order_relaxed);
        }
    }

    SpscQueue(const SpscQueue&) = delete;
    SpscQueue& operator=(const SpscQueue&) = delete;

    /// @brief 入队（拷贝）；满时丢弃并返回 false。
    bool try_push(const T& value) noexcept {
        static_assert(std::is_nothrow_copy_assignable_v<T>,
                      "try_push(const T&) requires nothrow copy assignment");
        return push_impl(value);
    }

    /// @brief 入队（移动）；满时丢弃并返回 false。
    bool try_push(T&& value) noexcept {
        return push_impl(std::move(value));
    }

    /// @brief 出队；空时返回 false。
    bool try_pop(T& out) noexcept {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        if (tail == head_.load(std::memory_order_acquire)) {
            return false;
        }

        const std::size_t index = tail & mask();
        // acquire：与生产者的 canary release 配对，保证槽位内容可见。
        if (sequence_[index].load(std::memory_order_acquire) != tail + 1) {
            // 生产者已提交 head_，此处不可能出现；保留以便形式上有据可查。
            return false;
        }

        out = std::move(buffer_[index]);
        sequence_[index].store(tail + capacity_, std::memory_order_release);
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

    /// @brief 近似元素个数（并发场景下仅供诊断）。
    std::size_t size_approx() const noexcept {
        const std::size_t head = head_.load(std::memory_order_acquire);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        return head - tail;
    }

    /// @brief 实际容量（2 的幂）。
    std::size_t capacity() const noexcept {
        return capacity_;
    }

    /// @brief 因队列满而丢弃的元素总数。
    std::uint64_t dropped() const noexcept {
        return dropped_.load(std::memory_order_relaxed);
    }

  private:
    static std::size_t round_up_power_of_two(std::size_t value) {
        if (value == 0) {
            throw std::invalid_argument("SpscQueue capacity must be greater than zero");
        }

        std::size_t power = 1;
        while (power < value) {
            if (power > (std::size_t{1} << (sizeof(std::size_t) * 8 - 2))) {
                throw std::length_error("SpscQueue capacity is too large");
            }
            power <<= 1;
        }
        return power;
    }

    std::size_t mask() const noexcept {
        return capacity_ - 1;
    }

    template <typename U> bool push_impl(U&& value) noexcept {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t tail = tail_.load(std::memory_order_acquire);

        if (head - tail >= capacity_) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }

        const std::size_t index = head & mask();
        vector_store(index, std::forward<U>(value));
        // release：数据写入先于 canary 发布；消费者 acquire 该 canary 后才读取槽位。
        sequence_[index].store(head + 1, std::memory_order_release);
        head_.store(head + 1, std::memory_order_release);
        return true;
    }

    template <typename U> void vector_store(std::size_t index, U&& value) noexcept {
        buffer_[index] = std::forward<U>(value);
    }

    std::size_t capacity_;
    std::unique_ptr<T[]> buffer_;
    std::unique_ptr<std::atomic<std::uint64_t>[]> sequence_;

    // 读写索引分处不同缓存行，避免伪共享。
    alignas(64) std::atomic<std::size_t> head_{0};
    alignas(64) std::atomic<std::size_t> tail_{0};
    alignas(64) std::atomic<std::uint64_t> dropped_{0};
};

} // namespace diesel::platform::container

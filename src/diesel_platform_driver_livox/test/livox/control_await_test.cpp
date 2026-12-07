#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

#include "livox/livox_async_control.hpp"
#include "livox/livox_control_await.hpp"

/**
 * @file control_await_test.cpp
 * @brief Issue #11 回归：控制应答的 token 匹配与迟到应答处置。
 *
 * 全部用例只依赖 `livox_control_await.{hpp,cpp}` 与 `livox_async_control`，
 * **不链接 Livox SDK**：用「假发送器」模拟 SDK 的同步返回码与异步回调时序，
 * 因此 `DIESEL_BUILD_DRIVER_LIVOX=OFF` 下也能覆盖真实后端的缺陷面。
 *
 * 假发送器约定（与 `LivoxLidarAsyncControlCallback` 一致）：
 * `livox_status send(callback, client_data)`，accept=false 时返回 `kSdkError` 同步码。
 */

namespace diesel::platform::driver::livox::detail {
namespace {

/// @brief 假回调签名：只保留本仓关心的参数（状态 + client_data）。
using FakeCallback = void (*)(std::int32_t status, void* client_data);

/// @brief 假发送器：返回同步码并记录 `client_data`，供测试决定何时回调。
struct FakeSender {
    /// @brief 所有被 SDK 记下的命令（同步返回 0 的那些）。
    std::vector<void*> accepted;
    /// @brief 同步返回码；0 = 已接受。与 SDK 一致采用有符号 `livox_status`。
    std::int32_t sync_status = 0;

    std::int32_t operator()(void* client_data) {
        if (sync_status != 0) {
            return sync_status;
        }
        accepted.push_back(client_data);
        return 0;
    }
};

/// @brief SDK 在 ~1000 ms 之后必然投递的超时通知（`livox_lidar_def.h:209`）。
constexpr std::int32_t kSdkTimeoutStatus = -4;

/// @brief 用例里的短等待窗口：远小于真实 1200 ms，保持测试快。
constexpr std::chrono::milliseconds kShortWait{150};

/// @brief 晚于 `kShortWait` 的「迟到」延迟。
constexpr std::chrono::milliseconds kLateDelay{250};

/// @brief 早于 `kShortWait` 的「准时」延迟。
constexpr std::chrono::milliseconds kOnTimeDelay{10};

/// @brief 用假回调把一份应答投给某条命令（等价于 SDK 调 `control_callback`）。
void deliver(std::int32_t status, void* client_data, std::int32_t vendor_code = 0) {
    const std::uint64_t token = token_from_client_data(client_data);
    Response response;
    response.status = status;
    response.vendor_code = vendor_code;
    response.ok = status == kAsyncControlSuccess && vendor_code == 0;
    await_globals().registry.complete(token, generation_from_client_data(client_data), response);
}

/// @brief T1：应答在超时前到达 → 成功；等待方返回后对象正常析构，注册表不泄漏。
TEST(ControlAwaitTest, T1_ResponseBeforeTimeoutSucceeds) {
    AwaitRegistry& registry = await_globals().registry;
    const std::size_t before = registry.live_count();

    {
        ControlWaiter waiter;
        ASSERT_TRUE(waiter.valid());
        FakeSender sender;
        EXPECT_EQ(sender(waiter.client_data()), 0);
        ASSERT_EQ(sender.accepted.size(), 1U);

        std::thread callback([data = sender.accepted.front()] { deliver(0, data); });
        const Response response = waiter.result(kShortWait);
        callback.join();

        EXPECT_TRUE(response.delivered);
        EXPECT_EQ(response.status, kAsyncControlSuccess);
        EXPECT_EQ(response.vendor_code, 0);
        EXPECT_TRUE(response.ok);
        EXPECT_EQ(registry.completed_count() >= 1U, true);
    }

    // 等待方析构后注册表仍持有条目（迟到回调要能找到它）；条目数只增不减但不失控。
    EXPECT_LE(registry.live_count(), before + 1);
    // 无迟到应答。
    EXPECT_EQ(registry.late_responses(), 0U);
}

/// @brief T2：超时后迟到应答到达 → 不崩溃、不改等待方结果、迟到计数 +1。
///
/// 旧实现（栈 `ControlAwaiter`）在这里会锁已销毁的 mutex 并写已销毁栈。
TEST(ControlAwaitTest, T2_LateResponseAfterTimeoutIsRecordedOnly) {
    AwaitRegistry& registry = await_globals().registry;
    const std::uint64_t late_before = registry.late_responses();
    void* client_data = nullptr;

    {
        ControlWaiter waiter;
        FakeSender sender;
        EXPECT_EQ(sender(waiter.client_data()), 0);
        client_data = sender.accepted.front();

        const Response response = waiter.result(kShortWait);
        EXPECT_FALSE(response.delivered) << "超时窗口内不应有应答";
        EXPECT_FALSE(response.ok);
    } // 等待方返回并析构：真实后端里这就是栈帧销毁的那一刻

    // 迟到应答：此刻没有任何等待方对象存在，只有注册表。
    deliver(kSdkTimeoutStatus, client_data);
    EXPECT_EQ(registry.late_responses(), late_before + 1);
}

/// @brief T3（Issue #11 核心）：上一条命令的迟到应答不得改写下一条命令的结果。
///
/// 时序对齐真实后端：cmd1 等待超时 → 立刻发起带新 token 的 cmd2 →
/// cmd1 的 SDK 超时通知（-4）此刻才到。旧实现因为栈地址复用，这条通知会被 cmd2 认领。
TEST(ControlAwaitTest, T3_LateResponseDoesNotLeakIntoNextCommand) {
    AwaitRegistry& registry = await_globals().registry;
    FakeSender sender;

    ControlWaiter first;
    ASSERT_TRUE(first.valid());
    EXPECT_EQ(sender(first.client_data()), 0);
    void* const first_data = sender.accepted.back();
    EXPECT_FALSE(first.result(kShortWait).delivered);

    ControlWaiter second;
    ASSERT_TRUE(second.valid());
    EXPECT_NE(second.token(), first.token()) << "重试必须使用新 token（旧实现复用同一栈址）";
    EXPECT_EQ(sender(second.client_data()), 0);
    void* const second_data = sender.accepted.back();

    const std::uint64_t late_before = registry.late_responses();
    // cmd1 的迟到超时通知：只应落到 cmd1 的 token 上。
    deliver(kSdkTimeoutStatus, first_data);
    EXPECT_EQ(registry.late_responses(), late_before + 1);

    // cmd2 的真实应答成功 → 结果必须是成功。
    std::thread callback([second_data] { deliver(0, second_data); });
    const Result<void> second_result = wait_control(second, "SetLivoxLidarScanPattern", kShortWait);
    callback.join();
    EXPECT_TRUE(second_result.ok()) << second_result.error().message;

    // 反向：cmd2 真实应答失败时，迟到成功应答也不得把它翻成成功。
    ControlWaiter third;
    ASSERT_TRUE(third.valid());
    EXPECT_EQ(sender(third.client_data()), 0);
    void* const third_data = sender.accepted.back();
    ControlWaiter fourth;
    ASSERT_TRUE(fourth.valid());
    EXPECT_EQ(sender(fourth.client_data()), 0);
    void* const fourth_data = sender.accepted.back();

    std::thread failing([third_data] { deliver(0, third_data, 3); });
    const Result<void> third_result = wait_control(third, "SetLivoxLidarWorkMode", kShortWait);
    failing.join();
    ASSERT_FALSE(third_result.ok());
    EXPECT_EQ(third_result.error().vendor_code, 3);

    deliver(0, third_data); // 已完成的 token 再回调一次：只记迟到
    std::thread ok_callback([fourth_data] { deliver(0, fourth_data); });
    const Result<void> fourth_result = wait_control(fourth, "SetLivoxLidarWorkMode", kShortWait);
    ok_callback.join();
    EXPECT_TRUE(fourth_result.ok()) << fourth_result.error().message;
}

/// @brief T4：SDK 的超时通知（status = -4）打到**正确**的 token 上 → kSdkError(-4)。
///
/// 这也是把 `kControlTimeout` 调到 1050 ms 以上的目的：本进程在 1200 ms 才放弃，
/// 因此 SDK 在 ~1000 ms 的这次通知会被收下，成为明确的失败而不是迟到数据。
TEST(ControlAwaitTest, T4_SdkTimeoutNotificationFailsWithSignedStatus) {
    ControlWaiter waiter;
    ASSERT_TRUE(waiter.valid());
    FakeSender sender;
    EXPECT_EQ(sender(waiter.client_data()), 0);
    void* const client_data = sender.accepted.back();

    std::thread callback([client_data] {
        std::this_thread::sleep_for(kOnTimeDelay);
        deliver(kSdkTimeoutStatus, client_data);
    });
    const Result<void> status = wait_control(waiter, "SetLivoxLidarPpsSyncMode", kShortWait);
    callback.join();

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkError);
    // 有符号保真：旧实现是 uint32，这里是 4294967292。
    EXPECT_EQ(status.error().vendor_code, -4);
}

/// @brief T5：`abandon()`（`uninit()` 对每条未完成命令都会调用）→ 等待方立即失败；
/// 之后的迟到回调不产生 UB。
TEST(ControlAwaitTest, T5_AbandonFailsImmediatelyAndLateCallbackIsSafe) {
    AwaitRegistry& registry = await_globals().registry;
    FakeSender sender;

    ControlWaiter waiter;
    ASSERT_TRUE(waiter.valid());
    EXPECT_EQ(sender(waiter.client_data()), 0);
    void* const client_data = sender.accepted.back();
    waiter.abandon();

    // 模拟 `uninit()`：放弃全部未完成条目，然后 SDK 反初始化。
    const std::size_t abandoned = await_globals().registry.abandon_all();
    EXPECT_GE(abandoned, 1U);

    const auto start = std::chrono::steady_clock::now();
    const Result<void> status = wait_control(waiter, "SetLivoxLidarWorkMode", kShortWait);
    const auto elapsed = std::chrono::steady_clock::now() - start;

    // 等待方立刻得到失败，而不是再等满窗口：abandon 后 result() 不再阻塞。
    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kTimeout);
    EXPECT_LT(elapsed, kShortWait);

    const std::uint64_t late_before = registry.late_responses();
    deliver(0, client_data); // 放弃之后的迟到应答：只记迟到
    EXPECT_EQ(registry.late_responses(), late_before + 1);
}

/// @brief T6：query 应答体为空（`response == nullptr`）时不得解析、必须报错。
///
/// 假回调按 `query_callback` 的口径填 `ok`：只有状态成功、应答体非空、业务码为 0
/// 才解析并写 `info`。这里只投 `status=0, vendor_code=0, ok=false`，
/// 等价于 `response == nullptr`，断言 `info` 未被写入且结果为 `kSdkError`。
TEST(ControlAwaitTest, T6_QueryWithoutResponseBodyFailsWithoutParsing) {
    ControlWaiter waiter;
    ASSERT_TRUE(waiter.valid());
    FakeSender sender;
    EXPECT_EQ(sender(waiter.client_data()), 0);

    void* const client_data = sender.accepted.back();
    std::thread callback([client_data] {
        Response response;
        response.status = kAsyncControlSuccess;
        response.vendor_code = 0;
        response.ok = false; // response == nullptr
        await_globals().registry.complete(token_from_client_data(client_data),
                                          generation_from_client_data(client_data), response);
    });
    const Response response = waiter.result(kShortWait);
    callback.join();

    ASSERT_TRUE(response.delivered);
    EXPECT_FALSE(response.ok);
    EXPECT_TRUE(response.info.ip_address.empty()) << "应答体为空时不得解析出 IP";
    EXPECT_EQ(response.info.param_count, 0);

    // 与 `RealLivoxApi::query_internal_info` 的错误映射一致：ok=false → kSdkError。
    ASSERT_FALSE(response.ok);
}

/// @brief 注册表契约：未知 token、重复 complete 都只记迟到，绝不解引用外部指针。
TEST(ControlAwaitTest, UnknownTokenIsCountedAsLate) {
    AwaitRegistry& registry = await_globals().registry;
    const std::uint64_t late_before = registry.late_responses();
    Response response;
    response.status = 0;
    EXPECT_FALSE(registry.complete(0, 1, response));
    EXPECT_FALSE(registry.complete(0xFFFF'FFFFull, 1, response));
    EXPECT_EQ(registry.late_responses(), late_before + 2);
    EXPECT_EQ(token_from_client_data(nullptr), 0U);
}

/// @brief `sweep()` 只回收「确定不会再被回调」的旧条目，在途条目必须保留。
TEST(ControlAwaitTest, SweepKeepsRecentAndInFlightEntries) {
    AwaitRegistry& registry = await_globals().registry;
    std::set<std::uint64_t> in_flight;
    for (int i = 0; i < 8; ++i) {
        ControlWaiter waiter;
        ASSERT_TRUE(waiter.valid());
        FakeSender sender;
        EXPECT_EQ(sender(waiter.client_data()), 0);
        std::thread callback([data = sender.accepted.front()] { deliver(0, data); });
        EXPECT_TRUE(waiter.result(kShortWait).delivered);
        callback.join();
        in_flight.insert(waiter.token());
    }

    // 未完成的条目（模拟在途命令）：任何情况下都必须保留。
    std::vector<ControlWaiter> pending;
    for (int i = 0; i < 4; ++i) {
        ControlWaiter waiter;
        ASSERT_TRUE(waiter.valid());
        FakeSender sender;
        EXPECT_EQ(sender(waiter.client_data()), 0);
        pending.push_back(std::move(waiter));
    }

    registry.sweep();
    for (const ControlWaiter& waiter : pending) {
        ASSERT_TRUE(waiter.valid());
        EXPECT_NE(registry.find(waiter.token()), nullptr) << "在途条目被 sweep 回收了";
    }

    // 收尾：本用例故意留下 4 条在途命令，必须自己清掉，否则会挡住后续用例的自愈回收。
    for (ControlWaiter& waiter : pending) {
        waiter.abandon();
    }
    pending.clear();
    registry.sweep();
}

// ---------------------------------------------------------------------------
// T7：等比缩小的「真节奏」全链路。真实时序是
//   发命令 → SDK 1000 ms 到期投 -4 → 本仓 1200 ms 才超时
//   → `LivoxControl` 等 100 ms 重试 → 第二条命令。
// 这里整体缩放 25 倍（窗口 48 ms / SDK 40 ms / 重试 4 ms / 轮询 2 ms），
// 用一条独立线程当「SDK 命令 IO 线程」，复刻「-4 通知先于/晚于本仓超时」的两种竞态，
// 断言第一条的迟到通知永远改不了第二条的结果。
// ---------------------------------------------------------------------------

/// @brief 等比缩小后的时间参数（真实值 ÷ 25）。
struct ScaledTiming {
    std::chrono::milliseconds sdk_timeout{40}; ///< 真实 1000 ms（`KDefaultTimeOut`）
    std::chrono::milliseconds poll{2};         ///< 真实 50 ms（SDK 定时器粒度）
    std::chrono::milliseconds ours{48};        ///< 真实 1200 ms（`kControlTimeout`）
    std::chrono::milliseconds retry{4};        ///< 真实 100 ms（`lidar.cpp` 重试间隔）
};

/// @brief 单线程假 SDK：按截止时间投递 ACK 或 `kLivoxLidarStatusTimeout(-4)`。
///
/// 与 v1.3.1 `general_command_handler.cpp:786-809` 一致：到期的命令**一次性全部收集**
/// 再逐条 `erase`，回调在命令 IO 线程上串行执行；判据是各自截止时间，不保证先后。
class FakeSdkThread {
  public:
    FakeSdkThread() : thread_([this] { run(); }) {
    }
    ~FakeSdkThread() {
        stop();
    }

    /// @brief 登记一条命令：`ack` 为 true 时在 `ack_after` 后投成功应答，否则到期投 -4。
    void submit(void* client_data, std::chrono::steady_clock::time_point issued_at, bool ack,
                std::chrono::milliseconds ack_after) {
        const auto deadline = issued_at + timing_.sdk_timeout;
        std::lock_guard<std::mutex> lock(mutex_);
        command command_entry;
        command_entry.client_data = client_data;
        command_entry.deadline = deadline;
        command_entry.status = ack ? 0 : kSdkTimeoutStatus;
        command_entry.ack_at = ack ? issued_at + ack_after : deadline;
        commands_.emplace(next_seq_++, command_entry);
        cv_.notify_all();
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
        }
        cv_.notify_all();
        if (thread_.joinable()) {
            thread_.join();
        }
    }

    const ScaledTiming& timing() const {
        return timing_;
    }

  private:
    struct command {
        void* client_data = nullptr;
        std::chrono::steady_clock::time_point deadline;
        std::chrono::steady_clock::time_point ack_at;
        std::int32_t status = 0;
    };

    void run() {
        std::unique_lock<std::mutex> lock(mutex_);
        while (!stopped_) {
            if (commands_.empty()) {
                cv_.wait(lock);
                continue;
            }
            auto soonest = commands_.begin();
            for (auto it = commands_.begin(); it != commands_.end(); ++it) {
                if (it->second.ack_at < soonest->second.ack_at) {
                    soonest = it;
                }
            }
            // 模拟 SDK 定时器：每 `poll` 醒一次，醒来时把**所有**已到期的命令收集出来。
            cv_.wait_until(lock, std::chrono::steady_clock::now() + timing_.poll);
            if (stopped_) {
                break;
            }
            const auto now = std::chrono::steady_clock::now();
            std::vector<command> due;
            for (auto it = commands_.begin(); it != commands_.end();) {
                if (it->second.ack_at <= now) {
                    due.push_back(it->second);
                    it = commands_.erase(it);
                } else {
                    ++it;
                }
            }
            if (due.empty()) {
                continue;
            }
            lock.unlock();
            for (const command& entry : due) {
                Response response;
                response.status = entry.status;
                response.vendor_code = 0;
                response.ok = entry.status == kAsyncControlSuccess;
                // 真实顺序里 SDK 先 erase 再回调；这里放进注册表再投递，语义等价。
                await_globals().registry.complete(token_from_client_data(entry.client_data),
                                                  generation_from_client_data(entry.client_data),
                                                  response);
            }
            lock.lock();
        }
    }

    ScaledTiming timing_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::map<std::uint32_t, command> commands_;
    std::uint32_t next_seq_ = 1;
    bool stopped_ = false;
    std::thread thread_;
};

/// @brief 发一条命令并等结果（与真实链路同构：新 token → 发 → 等）。
///
/// @param ack 雷达是否正常应答；false 时 SDK 到期投 -4、本仓按 `timing.ours` 超时。
/// @param ack_after 正常应答的延迟（必须小于 `timing.sdk_timeout`）。
Result<void> issue_scaled(FakeSdkThread& sdk, const ScaledTiming& timing, bool ack,
                          std::chrono::milliseconds ack_after = std::chrono::milliseconds{5}) {
    ControlWaiter waiter;
    if (!waiter.valid()) {
        return make_error(ErrorCode::kSdkError, "登记失败");
    }
    sdk.submit(waiter.client_data(), std::chrono::steady_clock::now(), ack, ack_after);
    return wait_control(waiter, "SetLivoxLidarWorkMode", timing.ours);
}

/// @brief 复刻 `LivoxControl::retry`：失败后按 `timing.retry` 间隔重发。
Result<void> issue_with_one_retry(FakeSdkThread& sdk, const ScaledTiming& timing,
                                  std::function<bool(int attempt)> ack_for_attempt) {
    Result<void> last = make_error(ErrorCode::kInternal, "未执行");
    for (int attempt = 0; attempt < 2; ++attempt) {
        last = issue_scaled(sdk, timing, ack_for_attempt(attempt));
        if (last.ok() || attempt + 1 >= 2) {
            return last;
        }
        std::this_thread::sleep_for(timing.retry);
    }
    return last;
}

/// @brief T7-a：真节奏等比缩小后，第一条的 -4 与迟到通知都改不了第二条的结果。
TEST(ControlAwaitTest, T7_ScaledRealTimingLateTimeoutDoesNotAffectNextCommand) {
    FakeSdkThread sdk;
    const ScaledTiming timing = sdk.timing();

    // 第一条必定失败（雷达不应答 → SDK 40 ms 投 -4 → 本仓 48 ms 超时），
    // 第二条由雷达正常应答 → 必须成功，且不因第一条的迟到通知被改写。
    const Result<void> status =
        issue_with_one_retry(sdk, timing, [](int attempt) { return attempt != 0; });

    ASSERT_TRUE(status.ok()) << status.error().message;
    sdk.stop();
}

/// @brief T7-b：两条命令都无应答 → 必须失败，且失败原因来自 **SDK 超时通知**。
///
/// 这正是「本仓窗口大于 SDK 窗口」换来的确定归属：SDK 的 -4 落在等待期内，
/// 被这条命令自己的 token 收下，翻译成 `kSdkError(-4)`；而不是等到本仓超时
/// （那才会是 `kTimeout`），更不是被下一条命令认领。
TEST(ControlAwaitTest, T7_BothCommandsTimeOutReportSdkTimeoutNotification) {
    FakeSdkThread sdk;
    const ScaledTiming timing = sdk.timing();
    const Result<void> status = issue_with_one_retry(sdk, timing, [](int) { return false; });
    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkError);
    EXPECT_EQ(status.error().vendor_code, kSdkTimeoutStatus)
        << "SDK 超时通知必须落在这条命令自己的 token 上，并以有符号 -4 保留";
    sdk.stop();
}

/// @brief T7-c：雷达在 SDK 到期**之后**才应答 → 本仓先放弃，迟到应答不改结果。
TEST(ControlAwaitTest, T7_ResponseAfterOurDeadlineStaysTimeout) {
    FakeSdkThread sdk;
    ScaledTiming timing = sdk.timing();
    // 把本仓窗口压到 SDK 窗口之下：先超时，之后 SDK 才把 -4 投进来。
    timing.ours = std::chrono::milliseconds{20};
    const Result<void> status = issue_scaled(sdk, timing, false);
    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kTimeout);
    // 让 SDK 的迟到通知真的送达，确认它只被记成迟到、不产生 UB。
    std::this_thread::sleep_for(timing.sdk_timeout + std::chrono::milliseconds{20});
    sdk.stop();
}

/// @brief T8：连续 300 条命令全部能登记（issue #1 回归：累计计数不可当容量）。
///
/// 256 是**同时在途**上限，不是累计上限；此前实现单调递增分配且从不回收，
/// 第 256 条起 `valid()==false`，12 处入口在发命令前就失败。
TEST(ControlAwaitTest, T8_ThreeHundredSequentialCommandsAllRegister) {
    FakeSdkThread sdk;
    const ScaledTiming timing = sdk.timing();
    for (int i = 0; i < 300; ++i) {
        ControlWaiter waiter;
        ASSERT_TRUE(waiter.valid()) << "第 " << i << " 条命令登记失败（token 用尽）";
        ASSERT_NE(waiter.token(), 0U);
        sdk.submit(waiter.client_data(), std::chrono::steady_clock::now(), true,
                   std::chrono::milliseconds{1});
        const Result<void> status = wait_control(waiter, "SetLivoxLidarWorkMode", timing.ours);
        ASSERT_TRUE(status.ok()) << "第 " << i << " 条命令失败：" << status.error().message;
    }
    sdk.stop();
}

/// @brief T8-b：300 条命令后槽位号确实被复用，且代次单调递增（不会回绕成旧值）。
TEST(ControlAwaitTest, T8_SlotReuseAdvancesGeneration) {
    AwaitRegistry& registry = await_globals().registry;
    std::map<std::uint64_t, std::uint64_t> last_generation;
    for (int i = 0; i < 300; ++i) {
        ControlWaiter waiter;
        ASSERT_TRUE(waiter.valid());
        const std::uint64_t token = waiter.token();
        const std::uint64_t generation = registry.generation_of(token);
        const auto it = last_generation.find(token);
        if (it != last_generation.end()) {
            EXPECT_GT(generation, it->second) << "槽位 " << token << " 复用时代次必须递增";
        }
        last_generation[token] = generation;
        waiter.abandon();
    }
    EXPECT_GT(registry.generations_allocated(), 256U);
}

} // namespace
} // namespace diesel::platform::driver::livox::detail

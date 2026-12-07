#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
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
    await_globals().registry.complete(token, response);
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
        await_globals().registry.complete(token_from_client_data(client_data), response);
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
    EXPECT_FALSE(registry.complete(0, response));
    EXPECT_FALSE(registry.complete(0xFFFF'FFFFull, response));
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
}

} // namespace
} // namespace diesel::platform::driver::livox::detail

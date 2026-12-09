#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "livox/livox_async_control.hpp"

namespace diesel::platform::driver::livox::detail {
namespace {

/// @brief 在等待期间模拟回调线程回写应答（经注册表，与 SDK 回调同一入口）。
void respond_after(void* client_data, std::int32_t status, std::int32_t ret_code,
                   std::chrono::milliseconds delay) {
    std::this_thread::sleep_for(delay);
    Response response;
    response.status = status;
    response.vendor_code = ret_code;
    response.ok = status == kAsyncControlSuccess && ret_code == 0;
    const std::uint64_t token = token_from_client_data(client_data);
    await_globals().registry.complete(token, generation_from_client_data(client_data), response);
}

/// @brief 测试用的短等待窗口：足够覆盖 5 ms 的应答延迟，又不拖慢用例。
constexpr std::chrono::milliseconds kShortWait{300};

/// @brief 雷达应答成功：SDK 状态与业务码都为 0。
TEST(LivoxAsyncControlTest, AcceptsSuccessfulResponse) {
    ControlWaiter waiter;
    std::thread responder(respond_after, waiter.client_data(), kAsyncControlSuccess, 0,
                          std::chrono::milliseconds(5));
    const Result<void> status = wait_control(waiter, "SetLivoxLidarWorkMode", kShortWait);
    responder.join();

    EXPECT_TRUE(status.ok()) << status.error().message;
}

/// @brief 同步码成功但雷达在应答里拒绝：必须报 kSdkError 并保留业务码。
///
/// 这条正是 B7-5 的回归用例：旧实现传 nullptr 回调，这一失败被完全静默。
TEST(LivoxAsyncControlTest, ReportsRadarRejection) {
    ControlWaiter waiter;
    std::thread responder(respond_after, waiter.client_data(), kAsyncControlSuccess, 3,
                          std::chrono::milliseconds(5));
    const Result<void> status = wait_control(waiter, "SetLivoxLidarPclDataType", kShortWait);
    responder.join();

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkError);
    EXPECT_EQ(status.error().vendor_code, 3);
    EXPECT_NE(status.error().message.find("被雷达拒绝"), std::string::npos);
}

/// @brief SDK 层状态失败：报 kSdkError，vendor_code 是 SDK 状态码。
TEST(LivoxAsyncControlTest, ReportsSdkStatusFailure) {
    ControlWaiter waiter;
    std::thread responder(respond_after, waiter.client_data(), 1, 0, std::chrono::milliseconds(5));
    const Result<void> status = wait_control(waiter, "SetLivoxLidarScanPattern", kShortWait);
    responder.join();

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkError);
    EXPECT_EQ(status.error().vendor_code, 1);
}

/// @brief SDK 的负状态码（超时通知 -4）必须原样保留，不得回绕成 4294967292。
TEST(LivoxAsyncControlTest, PreservesNegativeSdkStatus) {
    ControlWaiter waiter;
    constexpr std::int32_t kSdkTimeoutStatus = -4; // livox_lidar_def.h:209
    std::thread responder(respond_after, waiter.client_data(), kSdkTimeoutStatus, 0,
                          std::chrono::milliseconds(5));
    const Result<void> status = wait_control(waiter, "SetLivoxLidarDualEmit", kShortWait);
    responder.join();

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkError);
    EXPECT_EQ(status.error().vendor_code, kSdkTimeoutStatus);
}

/// @brief 完全没有应答：超时报 kTimeout（不无限阻塞 open）。
TEST(LivoxAsyncControlTest, TimesOutWithoutResponse) {
    ControlWaiter waiter;
    constexpr std::chrono::milliseconds kWait{100};
    const auto start = std::chrono::steady_clock::now();
    const Result<void> status = wait_control(waiter, "SetLivoxLidarDualEmit", kWait);
    const auto elapsed = std::chrono::steady_clock::now() - start;

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kTimeout);
    // 轮询粒度 25 ms：允许一个粒度的调度余量。
    EXPECT_GE(elapsed, kWait);
    EXPECT_LT(elapsed, kWait + std::chrono::milliseconds(200));
}

/// @brief 等待窗口必须严格大于 SDK 的超时窗口（1000 ms）加扫描粒度（50 ms）。
///
/// Issue #11 的根因是 800 ms < 1000 ms：SDK 的 `kLivoxLidarStatusTimeout` 必然落在
/// 本进程放弃之后，变成迟到数据。编译期断言防止有人把窗口改回去。
static_assert(kControlTimeout > kSdkCommandTimeout + kSdkTimeoutPollGranularity,
              "kControlTimeout 必须大于 SDK 的超时窗口，否则超时通知必然成为迟到应答");

} // namespace
} // namespace diesel::platform::driver::livox::detail

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "livox/livox_async_control.hpp"

namespace diesel::platform::driver::livox::detail {
namespace {

/// @brief 在等待期间模拟回调线程回写应答。
void respond_after(ControlAwaiter& awaiter, std::uint32_t status, std::uint8_t ret_code) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    {
        std::lock_guard<std::mutex> lock(awaiter.mutex);
        awaiter.done = true;
        awaiter.status = status;
        awaiter.ret_code = ret_code;
    }
    awaiter.cv.notify_one();
}

/// @brief 雷达应答成功：SDK 状态与业务码都为 0。
TEST(LivoxAsyncControlTest, AcceptsSuccessfulResponse) {
    ControlAwaiter awaiter;
    std::thread responder(respond_after, std::ref(awaiter), kAsyncControlSuccess, 0);
    const Result<void> status = wait_control(awaiter, "SetLivoxLidarWorkMode");
    responder.join();

    EXPECT_TRUE(status.ok()) << status.error().message;
}

/// @brief 同步码成功但雷达在应答里拒绝：必须报 kSdkError 并保留业务码。
///
/// 这条正是 B7-5 的回归用例：旧实现传 nullptr 回调，这一失败被完全静默。
TEST(LivoxAsyncControlTest, ReportsRadarRejection) {
    ControlAwaiter awaiter;
    std::thread responder(respond_after, std::ref(awaiter), kAsyncControlSuccess, 3);
    const Result<void> status = wait_control(awaiter, "SetLivoxLidarPclDataType");
    responder.join();

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkError);
    EXPECT_EQ(status.error().vendor_code, 3);
    EXPECT_NE(status.error().message.find("被雷达拒绝"), std::string::npos);
}

/// @brief SDK 层状态失败：报 kSdkError，vendor_code 是 SDK 状态码。
TEST(LivoxAsyncControlTest, ReportsSdkStatusFailure) {
    ControlAwaiter awaiter;
    std::thread responder(respond_after, std::ref(awaiter), 1, 0);
    const Result<void> status = wait_control(awaiter, "SetLivoxLidarScanPattern");
    responder.join();

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kSdkError);
    EXPECT_EQ(status.error().vendor_code, 1);
}

/// @brief 完全没有应答：超时报 kTimeout（不无限阻塞 open）。
TEST(LivoxAsyncControlTest, TimesOutWithoutResponse) {
    ControlAwaiter awaiter;
    const auto start = std::chrono::steady_clock::now();
    const Result<void> status = wait_control(awaiter, "SetLivoxLidarDualEmit");
    const auto elapsed = std::chrono::steady_clock::now() - start;

    ASSERT_FALSE(status.ok());
    EXPECT_EQ(status.error().code, ErrorCode::kTimeout);
    EXPECT_GE(elapsed, std::chrono::milliseconds(700)); // kControlTimeout 800 ms，留调度余量
    EXPECT_LT(elapsed, std::chrono::milliseconds(3000));
}

} // namespace
} // namespace diesel::platform::driver::livox::detail

#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>

#include "diesel/platform/result/result.hpp"

namespace diesel::platform::driver::livox::detail {

/// @brief 成功状态码。与 SDK 的 `kLivoxLidarStatusSuccess` 同值（0），
/// 这里自带一份，使等待逻辑不依赖 SDK 头文件（mock/单测可在 SDK OFF 下链接）。
inline constexpr std::uint32_t kAsyncControlSuccess = 0;

/// @brief 控制面等待雷达应答的上限；超过即判定超时并让调用方重试。
///
/// 来源：Livox SDK2 的异步控制命令由雷达经 UDP 应答，局域网单程通常 < 10 ms；
/// 800 ms 留出足够的重传余量，同时保证 `open()` 内的 5 次重试（`kConfigAttempts`）
/// 最坏总耗时可控（约 4 s），不会把断开网线拖成分钟级挂起。
inline constexpr std::chrono::milliseconds kControlTimeout{800};

/// @brief 异步控制回调（`LivoxLidarAsyncControlCallback` 语义）的结果载体。
///
/// SDK 约定：`status` 是 SDK 层状态，`ret_code` 是雷达在应答体里回的业务码，
/// 两者都必须为「成功」才算命令生效。只查同步返回码会漏掉后两者——设备可能接收了
/// 请求但在回调里报告失败（例如工作模式不支持、参数越界），这正是 B7-5 的成因。
struct ControlAwaiter {
    std::mutex mutex;
    std::condition_variable cv;
    /// @brief 是否已收到应答（成功或失败）。
    bool done = false;
    /// @brief SDK 层状态；只有 `kAsyncControlSuccess` 才算送达。
    std::uint32_t status = 1;
    /// @brief 雷达应答体里的业务码；0 表示雷达接受了命令。
    std::uint8_t ret_code = 0;
};

/**
 * @brief 等待一次异步控制命令的应答，并把失败翻译成 `ErrorCode`。
 *
 * 调用约定：调用方先用同步返回码判断「请求是否被 SDK 接受」，成功后再调用本函数等待
 * 雷达应答；同步失败时不应调用本函数（否则白白等满 `kControlTimeout`）。
 *
 * @param awaiter 由回调线程填写的结果载体。
 * @param operation 命令名（SDK 函数名），用于错误消息定位。
 * @return 应答成功返回空；超时返回 `kTimeout`，SDK 状态失败返回 `kSdkError`，
 *         雷达业务码非 0 返回 `kSdkError`（`vendor_code` = 业务码）。
 */
Result<void> wait_control(ControlAwaiter& awaiter, const char* operation);

} // namespace diesel::platform::driver::livox::detail
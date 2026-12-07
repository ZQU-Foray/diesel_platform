#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include "diesel/platform/result/result.hpp"
#include "livox/livox_control_await.hpp"

namespace diesel::platform::driver::livox::detail {

/// @brief 成功状态码。与 SDK 的 `kLivoxLidarStatusSuccess` 同值（0），
/// 这里自带一份，使等待逻辑不依赖 SDK 头文件（mock/单测可在 SDK OFF 下链接）。
inline constexpr std::int32_t kAsyncControlSuccess = 0;

/// @brief SDK 自己给每条命令定的应答超时（`KDefaultTimeOut`），单位毫秒。
///
/// 来源：Livox SDK2 v1.3.1 `sdk_core/comm/define.h:42` `const uint16_t KDefaultTimeOut = 1000;`。
/// 到期后 SDK 会**主动回调一次** `kLivoxLidarStatusTimeout`(-4)
/// （`sdk_core/command_handler/general_command_handler.cpp:786-810`）。
inline constexpr std::chrono::milliseconds kSdkCommandTimeout{1000};

/// @brief SDK 定时器扫描粒度，单位毫秒；SDK 的超时通知最多被推迟这么久。
///
/// 来源：Livox SDK2 v1.3.1 `sdk_core/base/multiple_io/multiple_io_base.cpp:31-40`，
/// 只有距上次检查超过 50 ms 才跑一轮到期命令。
inline constexpr std::chrono::milliseconds kSdkTimeoutPollGranularity{50};

/// @brief 在本进程内等待雷达应答的上限，**必须大于** SDK 的超时窗口（1000 + 50 ms）。
///
/// 为什么必须更大：SDK 每次超时都会回调一次 `kLivoxLidarStatusTimeout`。若本进程先放弃
/// （旧实现 800 ms < 1000 ms），这条通知必然落在「等待方已返回」之后；
/// 把窗口放到 SDK 超时之上，这条通知就会打到**它自己那条命令**的 token 上，
/// 变成一个明确的 `kSdkError(-4)`，而不是迟到数据。
///
/// 余量 150 ms 的来源：cmd 线程与服务端 epoll 线程之间的两次唤醒
/// （`multiple_io_base.cpp:31-40` 的 50 ms 粒度 + `command_handler.cpp` 的线程切换），
/// 150 ms 覆盖两轮扫描再留一半余量。总等待窗口因此为 1200 ms。
inline constexpr std::chrono::milliseconds kControlTimeout{
    kSdkCommandTimeout + kSdkTimeoutPollGranularity + std::chrono::milliseconds{150}};

/**
 * @brief 等待一次异步控制命令的应答，并把失败翻译成 `ErrorCode`。
 *
 * 调用约定：调用方先用同步返回码判断「请求是否被 SDK 接受」，成功后再调用本函数等待
 * 雷达应答；同步失败时不应调用本函数（否则白白等满 `kControlTimeout`）。
 *
 * 结果按 token 归档：`waiter` 只认自己的 token，别的命令（含上一条超时命令）的迟到应答
 * 不可能改写它的结果。
 *
 * @param waiter 由 `issue()` 把 `client_data()` 交给 SDK 的等待句柄。
 * @param operation 命令名（SDK 函数名），用于错误消息定位。
 * @param timeout 等待上限，默认 `kControlTimeout`；测试可传更短的值。
 * @return 应答成功返回空；超时返回 `kTimeout`，SDK 状态失败返回 `kSdkError`
 *         （`vendor_code` = 有符号 SDK 状态，例如超时通知是 -4），
 *         雷达业务码非 0 返回 `kSdkError`（`vendor_code` = 业务码）。
 */
Result<void> wait_control(ControlWaiter& waiter, const char* operation,
                          std::chrono::milliseconds timeout = kControlTimeout);

/**
 * @brief 把一份 `Response` 翻译成 `ErrorCode`（`wait_control` 与 query 共用）。
 *
 * 口径：未送达 → `kTimeout`；SDK 状态非 0 → `kSdkError`（有符号 `vendor_code`）；
 * 雷达业务码非 0 → `kSdkError`（`vendor_code` = 业务码，消息含「被雷达拒绝」）；
 * 否则成功。`ok` 字段不参与判定，交由各命令自己的回调解释。
 */
Result<void> control_result(const Response& response, const char* operation);

} // namespace diesel::platform::driver::livox::detail

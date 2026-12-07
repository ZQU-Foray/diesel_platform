#include "livox/livox_async_control.hpp"

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::driver::livox::detail {

Result<void> control_result(const Response& response, const char* operation) {
    if (!response.delivered) {
        return Result<void>(make_error(ErrorCode::kTimeout,
                                       std::string("Livox ") + operation + " 等待雷达应答超时"));
    }
    if (response.status != kAsyncControlSuccess) {
        // SDK 状态是有符号的：-4 是 SDK 的应答超时通知，-9 是发送失败，原样保留。
        return Result<void>(make_error(
            ErrorCode::kSdkError, std::string("Livox ") + operation + " 失败", response.status));
    }
    if (response.vendor_code != 0) {
        // 雷达接受了请求但拒绝执行：这是设备能力/参数问题，必须上报而不是当成成功。
        return Result<void>(make_error(ErrorCode::kSdkError,
                                       std::string("Livox ") + operation + " 被雷达拒绝",
                                       response.vendor_code));
    }
    return Result<void>();
}

Result<void> wait_control(ControlWaiter& waiter, const char* operation,
                          std::chrono::milliseconds timeout) {
    if (!waiter.valid()) {
        return make_error(ErrorCode::kSdkError,
                          std::string("Livox ") + operation + " 无法登记应答等待（槽位耗尽）");
    }
    return control_result(waiter.result(timeout), operation);
}

} // namespace diesel::platform::driver::livox::detail

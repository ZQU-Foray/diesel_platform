#include "livox/livox_async_control.hpp"

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::driver::livox::detail {

Result<void> wait_control(ControlAwaiter& awaiter, const char* operation) {
    std::unique_lock<std::mutex> lock(awaiter.mutex);
    if (!awaiter.cv.wait_for(lock, kControlTimeout, [&awaiter] { return awaiter.done; })) {
        return Result<void>(make_error(ErrorCode::kTimeout,
                                       std::string("Livox ") + operation + " 等待雷达应答超时"));
    }
    if (awaiter.status != kAsyncControlSuccess) {
        return Result<void>(make_error(ErrorCode::kSdkError,
                                       std::string("Livox ") + operation + " 失败",
                                       static_cast<std::int32_t>(awaiter.status)));
    }
    if (awaiter.ret_code != 0) {
        // 雷达接受了请求但拒绝执行：这是设备能力/参数问题，必须上报而不是当成成功。
        return Result<void>(make_error(ErrorCode::kSdkError,
                                       std::string("Livox ") + operation + " 被雷达拒绝",
                                       static_cast<std::int32_t>(awaiter.ret_code)));
    }
    return Result<void>();
}

} // namespace diesel::platform::driver::livox::detail
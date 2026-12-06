#pragma once

#include <chrono>
#include <string>
#include <vector>

#include "diesel/platform/result/result.hpp"

namespace diesel::platform::net {

/// 子进程执行结果；`exit_code` 为 127 表示程序不存在，被信号杀死时为 128+信号号。
struct ProcessOutput {
    int exit_code = -1;
    std::string out;
    std::string err;
    /// @brief 超过 `timeout` 被杀死（此时 `exit_code` = 128+SIGKILL = 137）。
    bool timed_out = false;
};

/// 命令执行抽象：真实实现走 fork+exec，测试用 FakeProcessRunner 记录调用。
class ProcessRunner {
  public:
    virtual ~ProcessRunner() = default;
    virtual Result<ProcessOutput> run(const std::vector<std::string>& argv) = 0;
};

/**
 * @brief fork+exec 直接执行命令（不经过 shell），stdout/stderr 并发收流。
 *
 * stdout 与 stderr 用 `poll` 同时读取：只先读一路时，子进程写满另一路
 * 管道（Linux 默认 64 KiB）就会阻塞在 `write`，父进程阻塞在 `read`，两边互等。
 *
 * 超过 `timeout()` 后 kill 子进程并返回 `timed_out = true`；超时或被杀都不视为
 * `run()` 本身失败（仍返回 `ProcessOutput`），由调用方按退出码判定。
 */
class ExecProcessRunner final : public ProcessRunner {
  public:
    /// 默认超时：`nmcli`/`pkexec` 正常 1 秒内返回，120 秒只兜住卡死与等授权。
    static constexpr std::chrono::milliseconds kDefaultTimeout{120000};

    explicit ExecProcessRunner(std::chrono::milliseconds timeout = kDefaultTimeout) noexcept
        : timeout_(timeout) {
    }

    Result<ProcessOutput> run(const std::vector<std::string>& argv) override;

    /// @brief 单次命令的总超时（从 fork 成功后计时，含等待子进程退出）。
    std::chrono::milliseconds timeout() const noexcept {
        return timeout_;
    }

  private:
    std::chrono::milliseconds timeout_;
};

} // namespace diesel::platform::net
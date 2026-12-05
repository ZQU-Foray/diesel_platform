#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <vector>

#include "diesel/platform/net/process.hpp"

namespace diesel::platform::net {
namespace {

/// 子进程先向 stderr 写 `bytes` 字节，再向 stdout 写一行。修复前（先读完 stdout
/// 再读 stderr）超过管道缓冲（64 KiB）时父进程阻塞在 stdout、子进程阻塞在 stderr。
std::vector<std::string> flood_stderr_then_stdout(std::size_t bytes) {
    return {"/bin/sh", "-c",
            "head -c " + std::to_string(bytes) +
                " /dev/zero | tr '\\0' 'E' 1>&2; "
                "echo done-on-stdout"};
}

/// 先写 `sentinel` 到 stderr（不换行），5 秒后才产生其余输出并退出。
std::vector<std::string> slow_command() {
    return {"/bin/sh", "-c", "printf sentinel 1>&2; sleep 5; echo finished"};
}

TEST(ProcessTest, CapturesBothStreamsWithoutDeadlock) {
    // 200000 B > 单次 recv/管道缓冲 64 KiB，远超旧实现的 8 KiB 响应窗口。
    ExecProcessRunner runner;
    const auto result = runner.run(flood_stderr_then_stdout(200000));
    ASSERT_TRUE(result.ok()) << result.error().message;
    EXPECT_FALSE(result.value().timed_out);
    EXPECT_EQ(result.value().exit_code, 0);
    EXPECT_EQ(result.value().out, "done-on-stdout\n");
    EXPECT_EQ(result.value().err.size(), 200000U);
    EXPECT_EQ(result.value().err.find_first_not_of('E'), std::string::npos);
}

TEST(ProcessTest, CapturesLargeStdout) {
    ExecProcessRunner runner;
    const auto result = runner.run({"/bin/sh", "-c", "head -c 200000 /dev/zero | tr '\\0' 'O'"});
    ASSERT_TRUE(result.ok()) << result.error().message;
    EXPECT_EQ(result.value().exit_code, 0);
    EXPECT_EQ(result.value().out.size(), 200000U);
    EXPECT_TRUE(result.value().err.empty());
}

TEST(ProcessTest, ReportsExitCode) {
    ExecProcessRunner runner;
    const auto result = runner.run({"/bin/sh", "-c", "echo boom 1>&2; exit 3"});
    ASSERT_TRUE(result.ok()) << result.error().message;
    EXPECT_EQ(result.value().exit_code, 3);
    EXPECT_EQ(result.value().err, "boom\n");
    EXPECT_FALSE(result.value().timed_out);
}

TEST(ProcessTest, ReportsMissingProgramAs127) {
    ExecProcessRunner runner;
    const auto result = runner.run({"/definitely/not/a/program"});
    ASSERT_TRUE(result.ok()) << result.error().message;
    EXPECT_EQ(result.value().exit_code, 127);
}

TEST(ProcessTest, KillsChildOnTimeout) {
    ExecProcessRunner runner{std::chrono::milliseconds(200)};
    const auto started = std::chrono::steady_clock::now();
    const auto result = runner.run(slow_command());
    const auto elapsed = std::chrono::steady_clock::now() - started;
    ASSERT_TRUE(result.ok()) << result.error().message;
    EXPECT_TRUE(result.value().timed_out);
    // 137 = 128 + SIGKILL(9)。
    EXPECT_EQ(result.value().exit_code, 137);
    // 已读到的 stderr 部分保留；子进程在 5 秒后才会写 stdout，被杀后拿不到。
    EXPECT_EQ(result.value().err, "sentinel");
    EXPECT_TRUE(result.value().out.empty());
    // 超时后必须及时返回，而不是等子进程自然结束（5 秒）。
    EXPECT_LT(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count(), 3000);
}

TEST(ProcessTest, RejectsEmptyArgv) {
    ExecProcessRunner runner;
    const auto result = runner.run({});
    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.error().code, ErrorCode::kInvalidArgument);
}

} // namespace
} // namespace diesel::platform::net
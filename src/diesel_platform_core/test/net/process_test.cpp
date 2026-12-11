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

/// 子进程关闭自己的 stdout，只向 stderr 写 `bytes` 字节。
/// 这是「只写单管道」最朴素的形态：dev 实现（先读 stdout 到 EOF）同样能过，
/// 因为关闭的 stdout 立刻 EOF。保留它只是为了锁住「单管道退化时行为不变」，
/// 真正能复现死锁的是下面的 stalled_stdout_flood_stderr。
std::vector<std::string> flood_stderr_stdout_closed(std::size_t bytes) {
    return {"/bin/sh", "-c",
            "exec 1>&-; "
            "head -c " +
                std::to_string(bytes) + " /dev/zero | tr '\\0' 'S' 1>&2"};
}

/// 孙进程持有 stdout 写端 `hold_seconds` 秒 → stdout 既不关闭也不立刻 EOF；
/// 子 shell 自身只往 stderr 写 `bytes` 字节。
/// 这是「只写一个管道、另一个管道一直没数据」的单管道死锁形态：dev 实现先
/// read_all(stdout) 阻塞等待 EOF，期间 stderr 写满 64 KiB 管道缓冲，子进程阻塞，
/// 双方互等（实测 dev 版 20 s 都无法返回，只能被 SIGALRM/SIGKILL 打断）。
std::vector<std::string> stalled_stdout_flood_stderr(std::size_t bytes, int hold_seconds) {
    return {"/bin/sh", "-c",
            "sleep " + std::to_string(hold_seconds) +
                " & "
                "head -c " +
                std::to_string(bytes) + " /dev/zero | tr '\\0' 'E' 1>&2"};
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

TEST(ProcessTest, CapturesSingleStreamWhenOtherClosed) {
    // 退化方向一：对端管道被关闭（立刻 EOF），行为必须不变。
    ExecProcessRunner runner{std::chrono::seconds(20)};
    const auto result = runner.run(flood_stderr_stdout_closed(1024 * 1024));
    ASSERT_TRUE(result.ok()) << result.error().message;
    EXPECT_FALSE(result.value().timed_out);
    EXPECT_EQ(result.value().exit_code, 0);
    EXPECT_TRUE(result.value().out.empty());
    EXPECT_EQ(result.value().err.size(), 1024U * 1024U);
    EXPECT_EQ(result.value().err.find_first_not_of('S'), std::string::npos);
}

TEST(ProcessTest, SingleStreamInFlightDoesNotStallTheOther) {
    // 退化方向二（真死锁）：stdout 既没关闭、也没有数据，且要 3 s 后才 EOF；
    // 子进程只往 stderr 写 1 MiB。先读完 stdout 的实现会一直等 stdout 的 EOF，
    // 而子进程被写满的 stderr 管道顶住——双方互等。
    // 修复后 poll 两路并发：stderr 边写边读，3 s 后 stdout EOF，正常返回。
    ExecProcessRunner runner{std::chrono::seconds(20)};
    const auto started = std::chrono::steady_clock::now();
    const auto result = runner.run(stalled_stdout_flood_stderr(1024 * 1024, 3));
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - started);

    ASSERT_TRUE(result.ok()) << result.error().message;
    EXPECT_FALSE(result.value().timed_out);
    EXPECT_EQ(result.value().exit_code, 0);
    EXPECT_EQ(result.value().err.size(), 1024U * 1024U);
    EXPECT_TRUE(result.value().out.empty());
    // 上界取 10 s：远小于兜底 120 s 默认超时，也远小于 dev 版「永不返回」。
    EXPECT_LT(elapsed.count(), 10000);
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
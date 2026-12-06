#include "diesel/platform/net/process.hpp"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <vector>

namespace diesel::platform::net {
namespace {

/// poll(2) 最短等待切片（毫秒）：只用于定期复查超时，不改变收流节奏。
constexpr int kPollSliceMs = 50;
/// 单次 read/write 缓冲（字节）；与管道容量 64 KiB 无关，只是搬运粒度。
constexpr std::size_t kReadChunk = 4096;
/// EINTR 时最多重试 16 次，避免信号风暴下空转。
constexpr int kEintrRetries = 16;
/// SIGKILL 后最多再等 5 秒回收（D 状态进程无法被强杀，不能无限等）。
constexpr int kKillGraceMs = 5000;

void close_fd(int& fd) {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
}

/// 把 pipe 的读端设成非阻塞：只在 poll 报可读时读，遇 EAGAIN 不会忙等。
bool set_nonblocking(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

} // namespace

Result<ProcessOutput> ExecProcessRunner::run(const std::vector<std::string>& argv) {
    if (argv.empty()) {
        return Error{ErrorCode::kInvalidArgument, "执行命令失败：argv 为空"};
    }

    int out_pipe[2] = {-1, -1};
    int err_pipe[2] = {-1, -1};
    if (::pipe2(out_pipe, O_CLOEXEC) != 0 || ::pipe2(err_pipe, O_CLOEXEC) != 0) {
        close_fd(out_pipe[0]);
        close_fd(out_pipe[1]);
        close_fd(err_pipe[0]);
        close_fd(err_pipe[1]);
        return Error{ErrorCode::kInternal, std::string("创建管道失败: ") + std::strerror(errno)};
    }

    std::vector<char*> args;
    args.reserve(argv.size() + 1);
    for (const auto& arg : argv) {
        args.push_back(const_cast<char*>(arg.c_str()));
    }
    args.push_back(nullptr);

    // fork 在可能多线程的进程里调用：子进程分支只能用 async-signal-safe 调用。
    const pid_t pid = ::fork();
    if (pid < 0) {
        close_fd(out_pipe[0]);
        close_fd(out_pipe[1]);
        close_fd(err_pipe[0]);
        close_fd(err_pipe[1]);
        return Error{ErrorCode::kInternal, std::string("fork 失败: ") + std::strerror(errno)};
    }
    if (pid == 0) {
        ::dup2(out_pipe[1], STDOUT_FILENO);
        ::dup2(err_pipe[1], STDERR_FILENO);
        ::close(out_pipe[0]);
        ::close(out_pipe[1]);
        ::close(err_pipe[0]);
        ::close(err_pipe[1]);
        ::execvp(args[0], args.data());
        ::_exit(127);
    }

    close_fd(out_pipe[1]);
    close_fd(err_pipe[1]);
    set_nonblocking(out_pipe[0]);
    set_nonblocking(err_pipe[0]);
    // 子进程若再把这两路管道交给孙进程（如 `sh -c 'sleep 5'`），孙进程会一直占着
    // 写端、EOF 永远等不到；超时与 waitpid 必须因此独立于 EOF 进度。
    const int out_reader = out_pipe[0];
    const int err_reader = err_pipe[0];

    ProcessOutput output;
    const auto deadline = std::chrono::steady_clock::now() + timeout_;
    bool timed_out = false;
    bool eof_out = false;
    bool eof_err = false;
    bool reaped = false;
    bool killed = false;
    int status = 0;

    // 1) 收流：两路并发，直到 EOF 或超时。
    while (!(eof_out && eof_err) && !timed_out) {
        if (std::chrono::steady_clock::now() >= deadline) {
            timed_out = true;
            break;
        }
        pollfd fds[2];
        int count = 0;
        int out_slot = -1;
        int err_slot = -1;
        if (!eof_out) {
            out_slot = count;
            fds[count++] = pollfd{out_reader, POLLIN, 0};
        }
        if (!eof_err) {
            err_slot = count;
            fds[count++] = pollfd{err_reader, POLLIN, 0};
        }
        const int ready = ::poll(fds, static_cast<nfds_t>(count), kPollSliceMs);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break; // poll 失败：按已收到的部分收尾
        }
        if (ready == 0) {
            continue;
        }
        // 只在 poll 报可读/HUP 时读，且读到 EAGAIN 为止；遇到其他错误视为该路结束。
        const auto drain = [](int fd, int revents, bool& eof, std::string& sink) {
            if ((revents & (POLLIN | POLLHUP | POLLERR)) == 0) {
                return;
            }
            char buffer[kReadChunk];
            for (int attempt = 0; attempt < kEintrRetries; ++attempt) {
                const ssize_t got = ::read(fd, buffer, sizeof(buffer));
                if (got > 0) {
                    sink.append(buffer, static_cast<std::size_t>(got));
                    continue;
                }
                if (got == 0 || (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK)) {
                    eof = true;
                    return;
                }
                if (errno != EINTR) {
                    return;
                }
            }
        };
        if (out_slot >= 0) {
            drain(out_reader, fds[out_slot].revents, eof_out, output.out);
        }
        if (err_slot >= 0) {
            drain(err_reader, fds[err_slot].revents, eof_err, output.err);
        }
    }
    close_fd(out_pipe[0]);
    close_fd(err_pipe[0]);

    // 2) 等子进程退出；超时则 SIGKILL。被杀的进程可能仍有孙进程占着管道，
    //    但上面的读端已关闭，本函数不会因此再阻塞。
    while (!reaped) {
        const pid_t done = ::waitpid(pid, &status, WNOHANG);
        if (done == pid || (done < 0 && errno != EINTR)) {
            reaped = true;
            break;
        }
        if (!timed_out && std::chrono::steady_clock::now() >= deadline) {
            timed_out = true;
        }
        if (timed_out && !killed) {
            ::kill(pid, SIGKILL);
            killed = true;
        }
        if (killed && std::chrono::steady_clock::now() >=
                          deadline + std::chrono::milliseconds(kKillGraceMs)) {
            break; // D 状态等不可强杀的进程：放弃等待，按 exit_code = -1 返回
        }
        ::poll(nullptr, 0, kPollSliceMs);
    }

    output.timed_out = timed_out;
    if (!reaped) {
        output.exit_code = -1;
    } else if (WIFEXITED(status)) {
        output.exit_code = WEXITSTATUS(status);
    } else if (WIFSIGNALED(status)) {
        output.exit_code = 128 + WTERMSIG(status);
    } else {
        output.exit_code = -1;
    }
    return output;
}

} // namespace diesel::platform::net
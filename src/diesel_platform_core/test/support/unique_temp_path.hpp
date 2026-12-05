#pragma once

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <string>
#include <system_error>

namespace diesel::platform::test {

/**
 * @brief 生成系统临时目录下全进程唯一的路径（只生成名字，不创建实体）。
 *
 * 唯一性由三部分组成：进程号、进程内单调计数、进程启动时随机生成的随机数种子。
 * 进程号保证并行 ctest（gtest 每个用例一个进程）之间互不相同；随机数种子保证
 * 同一台机器上不同时间运行的进程不会复用同一路径，即使进程号被内核回收。
 *
 * 注意：这里有意不使用进程内 static `std::atomic<unsigned>` 计数器作为唯一来源——
 * 计数器在每个进程都从 0 开始，跨进程会生成同名路径，而每个用例的析构都会
 * `remove_all` 自己认领的路径，于是并行执行时互相删除对方仍在使用的文件。
 */
class UniqueTemp {
  public:
    UniqueTemp() = delete;

    /// @brief 返回 `<temp_directory_path>/<prefix><pid>_<seq>_<random>`。
    static std::filesystem::path path(const std::string& prefix) {
        static const unsigned process_seed = [] {
            const auto now = static_cast<unsigned long long>(
                std::chrono::steady_clock::now().time_since_epoch().count());
            const std::atomic<unsigned> fallback{0};
            const unsigned long long mixed =
                now * 0x9E3779B97F4A7C15ULL ^ static_cast<unsigned long long>(::getpid()) ^
                static_cast<unsigned long long>(reinterpret_cast<std::size_t>(&fallback));
            return static_cast<unsigned>((mixed >> 32) ^ mixed);
        }();
        static std::atomic<unsigned> sequence{0};

        const unsigned seq = sequence.fetch_add(1);
        return std::filesystem::temp_directory_path() /
               (prefix + std::to_string(::getpid()) + "_" + std::to_string(seq) + "_" +
                std::to_string(process_seed));
    }
};

} // namespace diesel::platform::test
#pragma once

#include <filesystem>
#include <fstream>
#include <string>

#include "support/unique_temp_path.hpp"

namespace diesel::platform {
namespace test {
class UniqueTemp;
} // namespace test
} // namespace diesel::platform

namespace diesel::platform::config::test {

/**
 * @brief 在系统临时目录创建配置测试目录，析构时递归删除。
 *
 * 目录名由 test::UniqueTemp 生成，跨进程唯一（见
 * support/unique_temp_path.hpp）；
 * 并行 ctest 下各用例不会互相删除对方的目录。
 */
class TempConfigDir {
  public:
    TempConfigDir() : path_(::diesel::platform::test::UniqueTemp::path("diesel_config_test_")) {
        std::filesystem::create_directories(path_);
    }

    ~TempConfigDir() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }

    TempConfigDir(const TempConfigDir&) = delete;
    TempConfigDir& operator=(const TempConfigDir&) = delete;

    std::filesystem::path path() const {
        return path_;
    }

    /// @brief 写文件（可含子目录），返回文件路径。
    std::filesystem::path write(const std::string& name, const std::string& content) const {
        const std::filesystem::path file = path_ / name;
        std::filesystem::create_directories(file.parent_path());

        std::ofstream stream(file, std::ios::binary | std::ios::trunc);
        stream << content;
        return file;
    }

  private:
    std::filesystem::path path_;
};

} // namespace diesel::platform::config::test

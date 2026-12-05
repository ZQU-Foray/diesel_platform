#pragma once

#include <filesystem>
#include <fstream>
#include <string>
#include <utility>

#include "support/unique_temp_path.hpp"

namespace diesel::platform {
namespace test {
class UniqueTemp;
} // namespace test
} // namespace diesel::platform

namespace diesel::platform::param::test {

/**
 * @brief 在系统临时目录创建 YAML 文件，析构时删除。
 *
 * 文件名由 test::UniqueTemp 生成，跨进程唯一（见
 * support/unique_temp_path.hpp）；
 * 并行 ctest 下各用例不会互相删除对方仍在读取的文件。
 */
class TempYaml {
  public:
    explicit TempYaml(std::string content)
        : path_(::diesel::platform::test::UniqueTemp::path("diesel_platform_test_").string() +
                ".yaml") {
        write(std::move(content));
    }

    ~TempYaml() {
        std::error_code error;
        std::filesystem::remove(path_, error);
    }

    TempYaml(const TempYaml&) = delete;
    TempYaml& operator=(const TempYaml&) = delete;

    void write(std::string content) const {
        std::ofstream stream(path_, std::ios::binary | std::ios::trunc);
        stream << content;
    }

    std::string path() const {
        return path_.string();
    }

  private:
    std::filesystem::path path_;
};

} // namespace diesel::platform::param::test
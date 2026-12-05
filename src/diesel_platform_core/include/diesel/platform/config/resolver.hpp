#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "diesel/platform/param/result.hpp"
#include "diesel/platform/param/schema.hpp"
#include "document.hpp"
#include "snapshot.hpp"

namespace diesel::platform::config {

/**
 * @brief 环境变量提供者。
 *
 * 允许测试注入受控环境；生产使用 `ProcessEnvProvider`。
 */
class EnvProvider {
  public:
    virtual ~EnvProvider() = default;

    /// @brief 读取变量；不存在返回 `std::nullopt`。
    virtual std::optional<std::string> get(std::string_view name) const = 0;

    /**
     * @brief 枚举以 `prefix` 开头的**已存在**变量名，按字典序。
     *
     * 用于「多余 `DIESEL_*` 变量」检查。默认实现返回空列表：第三方提供者
     * 不做任何改动即可继续编译，代价只是跳过该检查（不误报）。
     */
    virtual std::vector<std::string> names(std::string_view /*prefix*/) const {
        return {};
    }
};

/// @brief 读取当前进程环境（`std::getenv`）。
class ProcessEnvProvider final : public EnvProvider {
  public:
    std::optional<std::string> get(std::string_view name) const override;
    std::vector<std::string> names(std::string_view prefix) const override;
};

/// @brief 内存环境变量表，用于测试。
class MapEnvProvider final : public EnvProvider {
  public:
    MapEnvProvider() = default;
    explicit MapEnvProvider(std::map<std::string, std::string, std::less<>> values);

    void set(std::string name, std::string value);
    std::optional<std::string> get(std::string_view name) const override;
    std::vector<std::string> names(std::string_view prefix) const override;

  private:
    std::map<std::string, std::string, std::less<>> values_;
};

/**
 * @brief 统一配置解析器。
 *
 * 功能：
 * - 按 `ConfigDocument` 的层顺序加载 YAML；
 * - 支持文件内顶层 `include:`（字符串或字符串序列，路径相对当前文件），
 *   深度与文件总数受 `ConfigDocument::max_include_depth` /
 *   `max_include_files` 限制，超限报 `kSourceFailure` 而不是栈溢出；
 * - 标量支持 `${ENV_VAR}` 替换；未定义变量报错；
 * - 文件层之后可选应用 `DIESEL_<PARAM>` 环境变量覆盖；归一化后落到同一
 *   变量的多个参数（`a.b_c` 与 `a_b.c`）报 `kInvalidSchema`，前缀下未声明
 *   的变量报 `kUnknownParam`；
 * - 同层内跨文件重复定义按 `ConfigDocument::conflicts` 处理，被覆盖的来源
 *   始终记录在 `ConfigSnapshot::superseded`；
 * - 使用 `param::ParamSchema` 做类型/范围/枚举校验；
 * - 记录每个显式值的来源文件（provenance）。
 *
 * 不负责：热加载、设备能力探测、机器人特定配置值。
 */
class ConfigResolver {
  public:
    explicit ConfigResolver(param::ParamSchema schema);

    /// @brief 使用当前进程环境加载。
    param::ParamResult load(const ConfigDocument& document, ConfigSnapshot& out) const;

    /// @brief 使用指定环境加载（测试/嵌入场景）。
    param::ParamResult load(const ConfigDocument& document, const EnvProvider& env,
                            ConfigSnapshot& out) const;

    const param::ParamSchema& schema() const noexcept {
        return schema_;
    }

  private:
    param::ParamSchema schema_;
};

} // namespace diesel::platform::config

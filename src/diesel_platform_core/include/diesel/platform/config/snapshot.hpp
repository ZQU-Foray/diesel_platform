#pragma once

#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "diesel/platform/param/snapshot.hpp"

namespace diesel::platform::config {

/**
 * @brief 被后续来源覆盖掉的一个显式值。
 *
 * 合并语义始终是「后者覆盖前者」；本记录只回答「我的值为什么没生效」。
 */
struct SupersededValue {
    /// @brief 参数名。
    std::string name;
    /// @brief 被覆盖值的来源：文件路径或 `env:<变量名>`。
    std::string source;
    /// @brief 覆盖发生的层级：配置层名，或 `env:<变量名>`。
    std::string layer;
};

/**
 * @brief 配置加载结果：已校验的值 + 每个值的来源。
 *
 * `values` 包含 schema 的全部参数（未显式配置的项使用默认值）；
 * `provenance` 只记录**显式提供过**的参数，值为来源文件路径或
 * `env:<变量名>`；`superseded` 记录每个被后续来源覆盖掉的显式值（按覆盖
 * 发生的顺序），用于诊断「同一参数在多个文件里给出不同值」。成功与失败
 * 两种结果都会填充它。
 */
struct ConfigSnapshot {
    param::ParamValueMap values;
    std::map<std::string, std::string, std::less<>> provenance;
    std::vector<SupersededValue> superseded;

    /// @brief 按名称查找值；不存在返回 `nullptr`。
    const param::ParamValue* find(std::string_view name) const noexcept {
        const auto found = values.find(name);
        return found == values.end() ? nullptr : &found->second;
    }

    /// @brief 按名称查找来源；默认值返回 `nullptr`。
    const std::string* source(std::string_view name) const noexcept {
        const auto found = provenance.find(name);
        return found == provenance.end() ? nullptr : &found->second;
    }
};

} // namespace diesel::platform::config

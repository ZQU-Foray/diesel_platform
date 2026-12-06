#pragma once

#include <string>

#include "diesel/platform/param/schema.hpp"
#include "snapshot.hpp"

namespace diesel::platform::config {

/**
 * @brief 配置导出工具：合并结果、schema 文档与 JSON Schema。
 *
 * 所有函数只做字符串生成，不读写文件，可用于 CLI 与 CI。
 */
class ConfigExporter {
  public:
    /// @brief 导出已合并的值；每行附带来源注释。
    static std::string dump(const ConfigSnapshot& snapshot);

    /// @brief 由 schema 生成 Markdown 表格，供文档/评审使用。
    static std::string schema_markdown(const param::ParamSchema& schema);

    /// @brief 由 schema 生成 JSON Schema（draft 2020-12 风格，嵌套结构）。
    ///
    /// 点分参数名（`camera.width`）被拆成嵌套的 `properties`，根与各层都声明
    /// `unevaluatedProperties: false`，因此 IDE 能提示"未知键"。schema 同时
    /// 声明 `include` 子树（字符串、字符串数组，或用同一 schema 校验的嵌套对象）。
    ///
    /// 该文件只做**编辑期提示与结构校验**：类型宽化（int -> double）、include
    /// 层叠、环境变量层等运行期语义只有 ConfigResolver 实现，schema 不重复
    /// 表达，也不作为运行期校验的权威（见 decision.md「B3-5」）。
    static std::string schema_json(const param::ParamSchema& schema);
};

} // namespace diesel::platform::config

#include "diesel/platform/config/exporter.hpp"

#include <cstddef>
#include <cstdint>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace diesel::platform::config {

namespace {

std::string escape_json(std::string_view text) {
    std::string escaped;
    escaped.reserve(text.size());

    for (const char value : text) {
        switch (value) {
        case '"':
            escaped += "\\\"";
            break;
        case '\\':
            escaped += "\\\\";
            break;
        case '\n':
            escaped += "\\n";
            break;
        case '\r':
            escaped += "\\r";
            break;
        case '\t':
            escaped += "\\t";
            break;
        default:
            if (static_cast<unsigned char>(value) < 0x20) {
                constexpr char kHex[] = "0123456789abcdef";
                escaped += "\\u00";
                escaped.push_back(kHex[(static_cast<unsigned char>(value) >> 4) & 0x0F]);
                escaped.push_back(kHex[static_cast<unsigned char>(value) & 0x0F]);
            } else {
                escaped.push_back(value);
            }
            break;
        }
    }
    return escaped;
}

std::string escape_markdown(std::string_view text) {
    std::string escaped;
    escaped.reserve(text.size());
    for (const char value : text) {
        if (value == '|') {
            escaped += "\\|";
        } else if (value == '\n' || value == '\r') {
            escaped.push_back(' ');
        } else {
            escaped.push_back(value);
        }
    }
    return escaped;
}

std::string quote_string(std::string_view text) {
    return "\"" + escape_json(text) + "\"";
}

std::string format_value(const param::ParamValue& value) {
    if (value.type() == param::ParamType::kString) {
        return quote_string(value.as_string());
    }
    return value.to_string();
}

std::string json_value(const param::ParamValue& value) {
    return format_value(value);
}

std::string json_type(param::ParamType type) {
    switch (type) {
    case param::ParamType::kBool:
        return "boolean";
    case param::ParamType::kInt:
        return "integer";
    case param::ParamType::kDouble:
        return "number";
    case param::ParamType::kString:
        return "string";
    }
    return "string";
}

std::string describe(const param::ParamSpec& spec) {
    std::string description = spec.description;
    if (!spec.unit.empty()) {
        if (!description.empty()) {
            description += " ";
        }
        description += "[" + spec.unit + "]";
    }
    if (!spec.source_note.empty()) {
        if (!description.empty()) {
            description += " ";
        }
        description += "(" + spec.source_note + ")";
    }
    return description;
}

std::string format_range(const param::ParamSpec& spec) {
    if (spec.minimum.has_value() && spec.maximum.has_value()) {
        return "[" + spec.minimum->to_string() + ", " + spec.maximum->to_string() + "]";
    }
    if (spec.minimum.has_value()) {
        return ">= " + spec.minimum->to_string();
    }
    if (spec.maximum.has_value()) {
        return "<= " + spec.maximum->to_string();
    }
    return "";
}

std::string format_allowed(const param::ParamSpec& spec) {
    std::string allowed;
    for (std::size_t index = 0; index < spec.allowed_values.size(); ++index) {
        if (index != 0) {
            allowed += ", ";
        }
        allowed += format_value(spec.allowed_values[index]);
    }
    return allowed;
}

} // namespace

std::string ConfigExporter::dump(const ConfigSnapshot& snapshot) {
    std::string output;
    for (const auto& [name, value] : snapshot.values) {
        output += name;
        output += ": ";
        output += format_value(value);
        if (const std::string* source = snapshot.source(name); source != nullptr) {
            output += "  # ";
            output += *source;
        }
        output.push_back('\n');
    }
    return output;
}

std::string ConfigExporter::schema_markdown(const param::ParamSchema& schema) {
    std::string output;
    output += "| 名称 | 类型 | 默认值 | 范围 | 枚举 | 热加载 | 说明 |\n";
    output += "|---|---|---|---|---|---|---|\n";

    for (const auto& spec : schema.specs()) {
        output += "| `";
        output += escape_markdown(spec.name);
        output += "` | ";
        output += param::to_string(spec.type);
        output += " | ";
        output += escape_markdown(format_value(spec.default_value));
        output += " | ";
        output += escape_markdown(format_range(spec));
        output += " | ";
        output += escape_markdown(format_allowed(spec));
        output += " | ";
        output += spec.hot_reloadable ? "是" : "否";
        output += " | ";
        output += escape_markdown(describe(spec));
        output += " |\n";
    }
    return output;
}

namespace {

/// @brief JSON Pointer（RFC 6901）转义：`~` -> `~0`、`/` -> `~1`。
std::string escape_pointer(std::string_view text) {
    std::string escaped;
    for (const char value : text) {
        if (value == '~') {
            escaped += "~0";
        } else if (value == '/') {
            escaped += "~1";
        } else {
            escaped.push_back(value);
        }
    }
    return escaped;
}

/// @brief 嵌套结构的节点：映射（可带叶子规格）或 `include` 子树。
struct SchemaNode {
    /// @brief 子节点，按名字排序，路径相对根。
    std::vector<std::pair<std::string, SchemaNode>> children;
    /// @brief 恰好落在本节点上的参数（点分名等于该路径）。
    const param::ParamSpec* leaf = nullptr;
};

SchemaNode& child(SchemaNode& node, const std::string& name) {
    for (auto& entry : node.children) {
        if (entry.first == name) {
            return entry.second;
        }
    }
    node.children.emplace_back(name, SchemaNode{});
    return node.children.back().second;
}

void insert_leaf(SchemaNode& root, const param::ParamSpec& spec) {
    SchemaNode* node = &root;
    std::size_t begin = 0;
    while (true) {
        const std::size_t dot = spec.name.find('.', begin);
        const std::string segment =
            spec.name.substr(begin, dot == std::string::npos ? std::string::npos : dot - begin);
        node = &child(*node, segment);
        if (dot == std::string::npos) {
            node->leaf = &spec;
            return;
        }
        begin = dot + 1;
    }
}

/// @brief 叶子属性内容（不含花括号）；内容内部统一缩进 6 空格，闭合花括号在 4 空格。
std::string leaf_body(const param::ParamSpec& spec) {
    std::string body;
    body += "\"type\": \"";
    body += json_type(spec.type);
    body += "\"";
    body += ",\n      \"default\": ";
    body += json_value(spec.default_value);

    if (spec.minimum.has_value()) {
        body += ",\n      \"minimum\": ";
        body += json_value(*spec.minimum);
    }
    if (spec.maximum.has_value()) {
        body += ",\n      \"maximum\": ";
        body += json_value(*spec.maximum);
    }
    if (!spec.allowed_values.empty()) {
        body += ",\n      \"enum\": [";
        for (std::size_t index = 0; index < spec.allowed_values.size(); ++index) {
            if (index != 0) {
                body += ", ";
            }
            body += json_value(spec.allowed_values[index]);
        }
        body += "]";
    }

    std::string description = describe(spec);
    if (!description.empty()) {
        body += ",\n      \"description\": \"";
        body += escape_json(description);
        body += "\"";
    }
    return body;
}

std::string render_node(const SchemaNode& node, const std::string& pointer, bool root) {
    if (root) {
        // 根节点：允许 `include:`，其余未知键（包括写成 `"a.b"` 的点分键）
        // 由 `unevaluatedProperties` 判为不允许的额外属性；运行期解析器才是权威。
        std::string output;
        output += "{\n";
        output += "  \"$schema\": \"https://json-schema.org/draft/2020-12/schema\",\n";
        output += "  \"$id\": \"https://github.com/ZQU-Foray/diesel_platform/config.schema.json\",\n";
        output += "  \"title\": \"diesel_platform configuration\",\n";
        output += "  \"description\": \"仅用于 IDE 提示与结构校验；运行期校验以 "
                  "ConfigResolver（含类型宽化、include、环境变量层）为准。\",\n";
        output += "  \"type\": \"object\",\n";
        output += "  \"required\": [\"include\"],\n";
        output += "  \"unevaluatedProperties\": false,\n";
        output += "  \"properties\": {\n";
        output += "    \"include\": {\n";
        output += "      \"description\": \"被包含的 YAML 路径，相对当前文件；"
                  "被包含文件按同一 schema 校验\",\n";
        output += "      \"oneOf\": [\n";
        output += "        {\"$ref\": \"./config.schema.json\"},\n";
        output += "        {\"type\": \"string\"},\n";
        output += "        {\"type\": \"array\", \"items\": {\"type\": \"string\"}}\n";
        output += "      ]\n";
        output += "    }";
        for (const auto& entry : node.children) {
            output += ",\n    \"";
            output += escape_json(entry.first);
            output += "\": ";
            output += render_node(entry.second, escape_pointer(entry.first), false);
        }
        output += "\n  }\n";
        output += "}\n";
        return output;
    }

    // 路径上有参数：`properties` 与参数约束互不排斥，两者并列。
    if (node.leaf != nullptr) {
        std::string output;
        output += "{\n";
        output += "      \"allOf\": [{\n        ";
        output += leaf_body(*node.leaf);
        output += "\n      }],\n";
        output += "      \"properties\": {\n";
        for (std::size_t index = 0; index < node.children.size(); ++index) {
            if (index != 0) {
                output += ",\n";
            }
            output += "        \"";
            output += escape_json(node.children[index].first);
            output += "\": ";
            output += render_node(node.children[index].second,
                                  pointer + "/" + escape_pointer(node.children[index].first),
                                  false);
        }
        output += "\n      },\n";
        output += "      \"unevaluatedProperties\": false\n";
        output += "    }";
        return output;
    }

    std::string output;
    output += "{\n";
    output += "      \"type\": \"object\",\n";
    if (node.children.empty()) {
        // 只有更深层的参数落在其后：此处是纯中间节点，不得出现未声明的键。
        output += "      \"propertyNames\": false\n";
        output += "    }";
        return output;
    }
    output += "      \"properties\": {\n";
    for (std::size_t index = 0; index < node.children.size(); ++index) {
        if (index != 0) {
            output += ",\n";
        }
        output += "        \"";
        output += escape_json(node.children[index].first);
        output += "\": ";
        output += render_node(node.children[index].second,
                              pointer + "/" + escape_pointer(node.children[index].first), false);
    }
    output += "\n      },\n";
    output += "      \"unevaluatedProperties\": false\n";
    output += "    }";
    return output;
}

} // namespace

std::string ConfigExporter::schema_json(const param::ParamSchema& schema) {
    SchemaNode root;
    for (const auto& spec : schema.specs()) {
        insert_leaf(root, spec);
    }
    return render_node(root, "", true);
}

} // namespace diesel::platform::config

#include "diesel/platform/config/resolver.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <filesystem>
#if defined(__unix__) || defined(__APPLE__)
#include <cstring>
extern char** environ;
#endif
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "diesel/platform/param/store.hpp"
#include "param/yaml_utils.hpp"

namespace diesel::platform::config {

namespace {

namespace fs = std::filesystem;

/// @brief 点分参数名 -> 环境变量名（不含前缀）。
///
/// 规则：小写字母大写化、大写字母与数字原样保留、其余字符（`.` 与 `_`）一律
/// 变成 `_`。该映射**不是单射**：`a.b_c` 与 `a_b.c` 都得到 `A_B_C`，
/// 因此调用方必须先用 EnvKeyIndex 检测冲突并在冲突时报错。
std::string normalize_env_key(std::string_view name) {
    std::string normalized;
    normalized.reserve(name.size());
    for (const char value : name) {
        if (value >= 'a' && value <= 'z') {
            normalized.push_back(static_cast<char>(value - 'a' + 'A'));
        } else if ((value >= 'A' && value <= 'Z') || (value >= '0' && value <= '9')) {
            normalized.push_back(value);
        } else {
            normalized.push_back('_');
        }
    }
    return normalized;
}

fs::path canonical_path(const fs::path& path) {
    std::error_code error;
    const fs::path canonical = fs::weakly_canonical(path, error);
    return error ? path : canonical;
}

fs::path resolve_include_path(const fs::path& including_file, const std::string& include) {
    fs::path resolved(include);
    if (resolved.is_relative()) {
        resolved = including_file.parent_path() / resolved;
    }
    return canonical_path(resolved);
}

std::optional<std::string> substitute_env(std::string_view text, const EnvProvider& env,
                                          const std::string& parameter_name,
                                          std::vector<param::ParamError>& errors) {
    std::string result;
    result.reserve(text.size());

    std::size_t position = 0;
    while (position < text.size()) {
        const std::size_t start = text.find("${", position);
        if (start == std::string_view::npos) {
            result.append(text.substr(position));
            break;
        }

        result.append(text.substr(position, start - position));

        const std::size_t end = text.find('}', start + 2);
        if (end == std::string_view::npos) {
            errors.push_back(param::detail::make_yaml_error(
                param::ParamErrorCode::kSourceFailure, parameter_name,
                "unterminated ${...} environment reference"));
            return std::nullopt;
        }

        const std::string_view variable = text.substr(start + 2, end - (start + 2));
        if (variable.empty()) {
            errors.push_back(param::detail::make_yaml_error(param::ParamErrorCode::kSourceFailure,
                                                            parameter_name,
                                                            "empty ${} environment reference"));
            return std::nullopt;
        }

        const std::optional<std::string> value = env.get(variable);
        if (!value.has_value()) {
            errors.push_back(param::detail::make_yaml_error(
                param::ParamErrorCode::kSourceFailure, parameter_name,
                "environment variable '" + std::string(variable) + "' is not defined"));
            return std::nullopt;
        }

        result.append(*value);
        position = end + 1;
    }

    return result;
}

class StackGuard {
  public:
    StackGuard(std::set<std::string>& stack, std::string key)
        : stack_(stack), key_(std::move(key)) {
    }

    ~StackGuard() {
        stack_.erase(key_);
    }

    StackGuard(const StackGuard&) = delete;
    StackGuard& operator=(const StackGuard&) = delete;

  private:
    std::set<std::string>& stack_;
    std::string key_;
};

/**
 * @brief 一层配置的加载累积状态。
 *
 * 一次 `ConfigResolver::load()` 中逐层复用，用来同时施加
 * 「include 嵌套深度」与「文件总数」两个上限。
 */
struct LoadBudget {
    std::size_t max_depth = 0;
    std::size_t max_files = 0;
    std::size_t files_loaded = 0;
};

void record_superseded(std::string_view name, std::string_view previous_source,
                       std::string_view previous_layer,
                       std::vector<SupersededValue>& superseded) {
    superseded.push_back(SupersededValue{std::string(name), std::string(previous_source),
                                         std::string(previous_layer)});
}

void load_file(const fs::path& file_path, const param::ParamSchema& schema, const EnvProvider& env,
               std::size_t depth, LoadBudget& budget, const std::string& layer_name,
               std::string& previous_layer, param::ParamValueMap& values,
               std::map<std::string, std::string, std::less<>>& provenance,
               std::set<std::string>& stack, std::vector<SupersededValue>& superseded,
               std::vector<param::ParamError>& errors) {
    const fs::path canonical = canonical_path(file_path);
    const std::string source = canonical.string();

    if (depth > budget.max_depth) {
        errors.push_back(param::detail::make_yaml_error(
            param::ParamErrorCode::kSourceFailure, source,
            "include depth exceeds limit " + std::to_string(budget.max_depth) +
                " (ConfigDocument::max_include_depth)"));
        return;
    }

    if (stack.count(source) != 0) {
        errors.push_back(param::detail::make_yaml_error(param::ParamErrorCode::kSourceFailure,
                                                        source, "include cycle detected"));
        return;
    }

    if (budget.files_loaded >= budget.max_files) {
        errors.push_back(param::detail::make_yaml_error(
            param::ParamErrorCode::kSourceFailure, source,
            "include file count exceeds limit " + std::to_string(budget.max_files) +
                " (ConfigDocument::max_include_files)"));
        return;
    }
    ++budget.files_loaded;

    std::error_code exists_error;
    if (!fs::is_regular_file(canonical, exists_error) || exists_error) {
        errors.push_back(param::detail::make_yaml_error(param::ParamErrorCode::kSourceFailure,
                                                        source, "config file does not exist"));
        return;
    }

    YAML::Node root;
    try {
        root = YAML::LoadFile(canonical.string());
    } catch (const YAML::Exception& error) {
        errors.push_back(param::detail::make_yaml_error(param::ParamErrorCode::kSourceFailure,
                                                        source, error.what()));
        return;
    }

    if (root.IsNull()) {
        return;
    }

    if (!root.IsMap()) {
        errors.push_back(
            param::detail::make_yaml_error(param::ParamErrorCode::kTypeMismatch, source,
                                           "root of the YAML document must be a mapping"));
        return;
    }

    stack.insert(source);
    const StackGuard guard(stack, source);

    if (root["include"]) {
        const YAML::Node include = root["include"];
        std::vector<std::string> includes;

        if (include.IsScalar()) {
            includes.push_back(include.Scalar());
        } else if (include.IsSequence()) {
            for (const auto& entry : include) {
                if (!entry.IsScalar()) {
                    errors.push_back(param::detail::make_yaml_error(
                        param::ParamErrorCode::kSourceFailure, source,
                        "include entries must be scalar paths"));
                    continue;
                }
                includes.push_back(entry.Scalar());
            }
        } else {
            errors.push_back(param::detail::make_yaml_error(
                param::ParamErrorCode::kSourceFailure, source,
                "include must be a scalar path or a sequence of paths"));
        }

        for (const auto& include_path : includes) {
            if (include_path.empty()) {
                errors.push_back(param::detail::make_yaml_error(
                    param::ParamErrorCode::kSourceFailure, source, "include path is empty"));
                continue;
            }
            load_file(resolve_include_path(canonical, include_path), schema, env, depth + 1,
                      budget, layer_name, previous_layer, values, provenance, stack, superseded,
                      errors);
        }
    }

    std::set<std::string> seen_in_file;
    for (const auto& item : root) {
        const YAML::Node& key_node = item.first;
        if (!key_node.IsScalar() || key_node.Scalar().empty()) {
            errors.push_back(
                param::detail::make_yaml_error(param::ParamErrorCode::kSourceFailure, source,
                                               "mapping keys must be non-empty scalars"));
            continue;
        }

        const std::string key = key_node.Scalar();
        if (key == "include") {
            continue;
        }

        std::vector<std::pair<std::string, YAML::Node>> leaves;
        param::detail::flatten_yaml_node(item.second, key, leaves, errors, source);

        for (const auto& [name, node] : leaves) {
            const param::ParamSpec* spec = schema.find(name);
            if (spec == nullptr) {
                errors.push_back(
                    param::detail::make_yaml_error(param::ParamErrorCode::kUnknownParam, name,
                                                   "parameter is not declared in schema"));
                continue;
            }

            if (!seen_in_file.insert(name).second) {
                errors.push_back(param::detail::make_yaml_error(
                    param::ParamErrorCode::kDuplicateParam, name,
                    "parameter appears more than once in the same file"));
                continue;
            }

            const std::optional<std::string> substituted =
                substitute_env(node.Scalar(), env, name, errors);
            if (!substituted.has_value()) {
                continue;
            }

            param::ParamValue value;
            param::ParamResult parsed =
                param::detail::parse_scalar_text(*spec, *substituted, value);
            if (!parsed.ok()) {
                errors.insert(errors.end(), parsed.errors().begin(), parsed.errors().end());
                continue;
            }

            // 跨 include / 跨层重复键：后者覆盖前者是既定合并语义，但必须留下
            // 被覆盖值的来源（见 ConfigSnapshot::superseded）。菱形 include 会
            // 让同一文件被读两次，此时来源相同，不算覆盖，不记录。
            if (const auto previous = provenance.find(name);
                previous != provenance.end() && previous->second != source) {
                // layer 记录「被覆盖值所属的层」，用于区分跨层覆盖与同层重复。
                record_superseded(previous->first, previous->second, previous_layer, superseded);
            }

            values[name] = value;
            provenance[name] = source;
            previous_layer = layer_name;
        }
    }
}

/// @brief 参数名 -> 环境变量名的反向索引，用于检测归一化冲突与多余变量。
///
/// `normalize_env_key` 不是单射：`a.b_c` 与 `a_b.c` 都落到 `A_B_C`。旧实现逐
/// spec 顺序覆盖，先写入的 `a.b_c` 会被后写入的 `a_b.c` 静默顶掉，且用户
/// 无从得知。这里把「变量名 -> 拥有它的参数列表」先算出来：出现多个参数共用
/// 同一变量时直接报错，其余情况也用它判断多余变量。
class EnvKeyIndex {
  public:
    EnvKeyIndex(const param::ParamSchema& schema, std::string_view prefix) {
        for (const auto& spec : schema.specs()) {
            owners_[std::string(prefix) + normalize_env_key(spec.name)].push_back(spec.name);
        }
    }

    /// @brief 变量名对应的参数列表；未声明参数返回空。
    const std::vector<std::string>* owners(std::string_view variable) const {
        const auto found = owners_.find(variable);
        return found == owners_.end() ? nullptr : &found->second;
    }

  private:
    std::map<std::string, std::vector<std::string>, std::less<>> owners_;
};

/// @brief 检测归一化冲突；只在变量确实存在时报错（不打扰未使用的变量）。
void check_env_ambiguity(const EnvKeyIndex& index, const EnvProvider& env,
                         std::vector<param::ParamError>& errors, std::set<std::string>& reported) {
    for (const auto& variable : env.names("")) {
        const std::vector<std::string>* owners = index.owners(variable);
        if (owners == nullptr || owners->size() < 2 || !env.get(variable).has_value()) {
            continue;
        }
        if (!reported.insert(variable).second) {
            continue;
        }

        std::string names;
        for (const auto& owner : *owners) {
            if (!names.empty()) {
                names += " / ";
            }
            names += owner;
        }
        errors.push_back(param::detail::make_yaml_error(
            param::ParamErrorCode::kInvalidSchema, variable,
            "environment variable '" + variable + "' is ambiguous: it maps to " + names +
                " ('.' and '_' both normalize to '_'; rename one of the parameters)"));
    }
}

void apply_env_layer(const param::ParamSchema& schema, const EnvProvider& env,
                     const std::string& prefix, param::ParamValueMap& values,
                     std::map<std::string, std::string, std::less<>>& provenance,
                     std::vector<SupersededValue>& superseded,
                     std::vector<param::ParamError>& errors) {
    for (const auto& spec : schema.specs()) {
        const std::string variable = prefix + normalize_env_key(spec.name);
        const std::optional<std::string> raw = env.get(variable);
        if (!raw.has_value()) {
            continue;
        }

        param::ParamValue value;
        param::ParamResult parsed = param::detail::parse_scalar_text(spec, *raw, value);
        if (!parsed.ok()) {
            for (auto error : parsed.errors()) {
                error.message = variable + ": " + error.message;
                errors.push_back(std::move(error));
            }
            continue;
        }

        if (const auto previous = provenance.find(spec.name); previous != provenance.end()) {
            // 记录被环境层顶掉的文件来源，便于回答「为什么我的 YAML 没生效」。
            record_superseded(spec.name, previous->second, "env:" + variable, superseded);
        }

        values[spec.name] = value;
        provenance[spec.name] = "env:" + variable;
    }
}

} // namespace

std::optional<std::string> ProcessEnvProvider::get(std::string_view name) const {
    const std::string owned(name);
    const char* value = std::getenv(owned.c_str());
    if (value == nullptr) {
        return std::nullopt;
    }
    return std::string(value);
}

std::vector<std::string> ProcessEnvProvider::names(std::string_view prefix) const {
    std::vector<std::string> result;
#if defined(__unix__) || defined(__APPLE__)
    // POSIX/C 标准：POSIX 起 `environ` 是明文声明的全局变量。
    for (char** entry = environ; entry != nullptr && *entry != nullptr; ++entry) {
        const char* value = *entry;
        const char* separator = std::strchr(value, '=');
        if (separator == nullptr) {
            continue;
        }
        const std::size_t length = static_cast<std::size_t>(separator - value);
        if (length >= prefix.size() && std::string_view(value, length).substr(0, prefix.size()) == prefix) {
            result.emplace_back(value, length);
        }
    }
#endif
    return result;
}

MapEnvProvider::MapEnvProvider(std::map<std::string, std::string, std::less<>> values)
    : values_(std::move(values)) {
}

void MapEnvProvider::set(std::string name, std::string value) {
    values_[std::move(name)] = std::move(value);
}

std::optional<std::string> MapEnvProvider::get(std::string_view name) const {
    const auto found = values_.find(name);
    if (found == values_.end()) {
        return std::nullopt;
    }
    return found->second;
}

std::vector<std::string> MapEnvProvider::names(std::string_view prefix) const {
    std::vector<std::string> result;
    auto it = values_.lower_bound(prefix);
    for (; it != values_.end() && it->first.size() >= prefix.size() && std::string_view(it->first).substr(0, prefix.size()) == prefix; ++it) {
        result.push_back(it->first);
    }
    return result;
}

ConfigResolver::ConfigResolver(param::ParamSchema schema) : schema_(std::move(schema)) {
}

param::ParamResult ConfigResolver::load(const ConfigDocument& document, ConfigSnapshot& out) const {
    const ProcessEnvProvider env;
    return load(document, env, out);
}

param::ParamResult ConfigResolver::load(const ConfigDocument& document, const EnvProvider& env,
                                        ConfigSnapshot& out) const {
    out = ConfigSnapshot{};

    std::vector<param::ParamError> errors;
    for (const auto& layer : document.layers) {
        if (layer.path.empty()) {
            continue;
        }

        std::error_code exists_error;
        const bool exists = fs::is_regular_file(layer.path, exists_error);
        if (exists_error || !exists) {
            if (layer.required) {
                errors.push_back(param::detail::make_yaml_error(
                    param::ParamErrorCode::kSourceFailure, layer.name,
                    "required config file not found: " + layer.path.string()));
            }
            continue;
        }

        const std::size_t superseded_before = out.superseded.size();
        std::set<std::string> stack;
        LoadBudget budget;
        budget.max_depth = document.max_include_depth;
        budget.max_files = document.max_include_files;
        std::string previous_layer;
        load_file(layer.path, schema_, env, /*depth=*/1u, budget, layer.name, previous_layer,
                  out.values, out.provenance, stack, out.superseded, errors);

        if (document.conflicts == ConflictPolicy::kDiagnose) {
            // 同一层内被后加载文件覆盖即视为重复定义；菱形 include 的重复加载
            // 来源与被覆盖者相同，已在 load_file 中排除。
            std::set<std::string, std::less<>> reported;
            for (std::size_t index = superseded_before; index < out.superseded.size(); ++index) {
                const SupersededValue& entry = out.superseded[index];
                if (entry.layer != layer.name || !reported.insert(entry.name).second) {
                    continue;
                }
                errors.push_back(param::detail::make_yaml_error(
                    param::ParamErrorCode::kDuplicateParam, entry.name,
                    "parameter is defined in more than one file of layer '" + layer.name +
                        "': " + entry.source + " is overridden by another file; "
                        "set conflicts to kApplyInOrder to keep the last value"));
            }
        }
    }

    if (!errors.empty()) {
        return param::ParamResult::failure(std::move(errors));
    }

    if (document.enable_env_layer) {
        const EnvKeyIndex index(schema_, document.env_prefix);

        std::set<std::string> reported;
        check_env_ambiguity(index, env, errors, reported);
        if (!reported.empty()) {
            return param::ParamResult::failure(std::move(errors));
        }

        // 严格未知键：前缀下既不属于任何参数、又确实存在于环境中的变量，
        // 说明用户敲错了参数名（旧实现静默忽略）。提供者若不支持枚举
        // （`names()` 返回空）本检查自动跳过；`${...}` 引用与变量名前缀无关，
        // 不受影响。
        for (const auto& variable : env.names(document.env_prefix)) {
            if (index.owners(variable) != nullptr ||
                variable.size() == document.env_prefix.size()) {
                // 只有前缀、没有后缀的名字不可能是任何参数，不算敲错。
                continue;
            }
            errors.push_back(param::detail::make_yaml_error(
                param::ParamErrorCode::kUnknownParam, variable,
                "unrecognized environment variable '" + variable +
                    "': not declared in schema"));
        }
        if (!errors.empty()) {
            return param::ParamResult::failure(std::move(errors));
        }

        apply_env_layer(schema_, env, document.env_prefix, out.values, out.provenance,
                        out.superseded, errors);
        if (!errors.empty()) {
            return param::ParamResult::failure(std::move(errors));
        }
    }

    // 复用参数存储完成类型/范围/枚举校验，并做 int -> double 宽化。
    param::ParamStore store(schema_);
    param::ParamResult applied = store.apply(out.values, param::ParamUpdateOrigin::kInitialLoad);
    if (!applied.ok()) {
        return applied;
    }

    out.values = store.snapshot()->values();
    return param::ParamResult::success();
}

} // namespace diesel::platform::config

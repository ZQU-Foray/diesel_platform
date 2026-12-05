#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

namespace diesel::platform::config {

/**
 * @brief 配置文件中一层。
 *
 * 典型顺序：`shared` → `<robot>` → `local`。
 * 后加载的层覆盖先加载的同名参数。
 */
struct ConfigLayer {
    /// @brief 层名称，用于日志与诊断（如 `shared` / `sentry` / `local`）。
    std::string name;
    /// @brief YAML 文件路径。
    std::filesystem::path path;
    /// @brief 文件不存在时是否报错；可选层缺失时跳过。
    bool required = true;
};

/**
 * @brief 同一层内多个文件定义同一参数时的处理策略。
 */
enum class ConflictPolicy {
    /// @brief 保持既有合并语义：后加载的文件覆盖先加载的（默认，不报错）。
    kApplyInOrder = 0,
    /// @brief 同层内跨文件重复定义同名参数时报错（`kDuplicateParam`）。
    kDiagnose = 1,
};

/**
 * @brief 配置文档：有序的层集合 + 环境变量覆盖策略。
 *
 * 该类型只描述“加载什么”，不读取文件；解析与校验由 `ConfigResolver` 完成。
 */
struct ConfigDocument {
    std::vector<ConfigLayer> layers;
    /// @brief 是否在所有文件层之后应用 `DIESEL_<PARAM>` 环境变量覆盖。
    bool enable_env_layer = true;
    /// @brief 环境变量前缀；默认 `DIESEL_`。
    std::string env_prefix = "DIESEL_";
    /**
     * @brief `include` 嵌套深度上限（顶层层文件深度为 1）。
     *
     * 配置是外部输入，深链 include 在无上限时会递归到栈溢出。取 32：
     * 真实配置栈是「shared → 兵种 → local → 设备片段」四层量级，32 留出
     * 一个数量级余量，同时远低于 8 MiB 栈溢出所需的 200+ 帧。
     */
    std::size_t max_include_depth = 32;
    /**
     * @brief 一个层允许加载的文件总数上限（含层文件本身与全部 include）。
     *
     * 取 1000：正常配置仓每层在百级以内，1000 足以覆盖整机拆分文件，
     * 同时限制单个 layer 的加载时间与内存。
     */
    std::size_t max_include_files = 1000;
    /**
     * @brief 同层内跨文件重复定义同名参数的处理策略；默认保持既有语义。
     *
     * 无论哪种策略，被覆盖的来源都记录在 `ConfigSnapshot::superseded` 中。
     */
    ConflictPolicy conflicts = ConflictPolicy::kApplyInOrder;

    void add_layer(std::string name, std::filesystem::path path, bool required = true) {
        layers.push_back(ConfigLayer{std::move(name), std::move(path), required});
    }
};

} // namespace diesel::platform::config

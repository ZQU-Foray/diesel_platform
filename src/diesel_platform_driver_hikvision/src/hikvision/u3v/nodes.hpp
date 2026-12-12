#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>

#include "diesel/platform/result/result.hpp"
#include "hikvision/u3v/features.hpp"
#include "hikvision/u3v/register_io.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief 写后读回的重试参数。
 *
 * U3V 设备的节点写入不保证立刻反映到下一次 READ_MEMORY：t1/t2 真机证据里
 * Gain 写完立即读回仍是旧值，关闭再打开（约 800 ms）后才看到新值。S2 的验收
 * 要求把「写后读回」限制在 250–400 ms 内、最多 20 轮，因此默认值是
 * 400 ms 总窗口、20 轮、每轮间隔 20 ms（20 × 20 ms = 400 ms）。
 *
 * `sleep` 可在单测里替换成空操作，让超时用例瞬间跑完且不引入真实等待。
 */
struct NodeAccessOptions {
    std::chrono::milliseconds readback_timeout{400};
    std::chrono::milliseconds readback_interval{20};
    int readback_rounds = 20;
    std::function<void(std::chrono::milliseconds)> sleep;
};

/// @brief Gain 寄存器 raw → dB，斜率/偏移取自 @p node 的 XML 公式参数。
double gain_raw_to_db(const NodeModel& node, std::int64_t raw);
/// @brief dB → Gain 寄存器 raw（四舍五入，不含钳位），参数取自 @p node。
std::int64_t gain_db_to_raw(const NodeModel& node, double db);

/**
 * @brief 在 `FeatureModel` 之上执行按名字的节点读写。
 *
 * 语义约定：
 * - 类型检查是严格的：对整数节点（`NodeKind::kInteger`）调用 float 读写会返回
 *   `kInvalidArgument`，绝不做位型重解释；
 * - `<Float>` 但寄存器是整数（ExposureTime / AcquisitionFrameRate）的节点，
 *   写 float 时按数值四舍五入后写入整数寄存器；
 * - 节点不可写（RO）返回 `kNotSupported`，未知节点返回 `kInvalidArgument`；
 * - 每次写成功后都做读回校验，失败在 `readback_timeout` 内按
 *   `readback_rounds` 轮重试，仍未生效返回 `kTimeout`；
 * - 所有错误 message 都带节点名（能解析到地址时也带地址）。
 *
 * 生命周期：`NodeAccess` 只保存 `RegisterIo` 与 `FeatureModel` 的引用，
 * 二者都必须比它活得久；`FeatureModel` 通常由 `build_feature_model()` 返回后
 * 放在调用方（例如 Camera）里。
 */
class NodeAccess {
  public:
    /**
     * @param io 寄存器读写接缝。
     * @param model 由同一份 GenICam XML 建立的模型。
     * @param options 写后读回策略；默认值适用于真机，单测可注入 no-op sleep。
     */
    NodeAccess(RegisterIo& io, const FeatureModel& model,
               NodeAccessOptions options = NodeAccessOptions());

    /// @brief 按名字找节点模型，不存在返回 nullptr。
    const NodeModel* find(std::string_view name) const;

    /// @brief 读整数；节点必须是 `kInteger`（IntReg/Integer）。
    Result<std::int64_t> read_int(std::string_view name);
    /// @brief 写整数并读回校验。
    Result<void> write_int(std::string_view name, std::int64_t value);

    /// @brief 读浮点（Float/FloatReg，或 Float-over-IntReg 的数值换算）。
    Result<double> read_float(std::string_view name);
    /// @brief 写浮点并读回校验；Gain 会按 XML 的 raw 范围钳位、按 0.0359 系数换算。
    Result<void> write_float(std::string_view name, double value);

    /// @brief 读枚举的整数值；节点必须是 `kEnumeration`。
    Result<std::int64_t> read_enum(std::string_view name);
    /// @brief 读枚举项名字；寄存器里的值不在表里时返回 `kInvalidArgument`。
    Result<std::string> read_enum_name(std::string_view name);
    /// @brief 按枚举项名字写枚举（名字 → 值，未知名字返回 `kInvalidArgument`）。
    Result<void> write_enum(std::string_view name, std::string_view entry_name);
    /// @brief 按枚举整数值写（值不在表里返回 `kInvalidArgument`）。
    Result<void> write_enum_value(std::string_view name, std::int64_t value);

    /// @brief 读布尔；节点必须是 `kBoolean`。
    Result<bool> read_bool(std::string_view name);
    /// @brief 写布尔并读回校验。
    Result<void> write_bool(std::string_view name, bool value);

    /// @brief 读定长字符串寄存器（去掉尾部 NUL/空格）。
    Result<std::string> read_string(std::string_view name);
    /// @brief 写定长字符串（不足补 0，超长返回 `kInvalidArgument`）。
    Result<void> write_string(std::string_view name, std::string_view value);

    /// @brief 执行命令节点（向 CommandValue 写一次 `command_value`）。
    Result<void> execute(std::string_view name);

  private:
    const NodeModel* require(std::string_view name) const;
    Result<void> check_readable(const NodeModel& node) const;
    Result<void> check_writable(const NodeModel& node) const;
    Result<void> check_address(const NodeModel& node) const;

    Result<std::int64_t> read_integer_raw(const NodeModel& node);
    Result<void> write_integer_raw(const NodeModel& node, std::int64_t value);
    Result<double> read_real_raw(const NodeModel& node);
    Result<void> write_real_raw(const NodeModel& node, double value);
    Result<std::int64_t> read_unit_register(const NodeModel& node);

    Result<void> verify_integer(const NodeModel& node, std::int64_t expected);
    Result<void> verify_bytes(const NodeModel& node, const std::vector<std::uint8_t>& expected);

    RegisterIo& io_;
    const FeatureModel& model_;
    NodeAccessOptions options_;
};

} // namespace diesel::platform::driver::hikvision::u3v

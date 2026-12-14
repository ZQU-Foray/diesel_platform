#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "diesel/platform/result/result.hpp"
#include "hikvision/u3v/xml.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief 节点的 GenICam 语义类型。
 *
 * 对应 XML 里的 `<Integer>`/`<Float>`/`<Enumeration>`/`<Boolean>`/`<Command>`/`<String>`；
 * 直接出现的寄存器（IntReg/FloatReg/StringReg）也建模成对应类型，便于 S3 诊断。
 */
enum class NodeKind {
    kInteger,     ///< 整数（`<Integer>` 或 `IntReg`）。
    kFloat,       ///< 浮点（`<Float>` 或 `FloatReg`）。
    kEnumeration, ///< 枚举（`<Enumeration>`），寄存器里存整数值。
    kBoolean,     ///< 布尔（`<Boolean>`），寄存器里存 0/1。
    kCommand,     ///< 命令（`<Command>`），向 CommandValue 写一次即触发。
    kString,      ///< 字符串（`<String>` 或 `StringReg`）。
};

/// @brief 节点最终落到的那块寄存器的编码类型。
enum class RegisterType {
    kInteger, ///< 整数寄存器（IntReg/MaskedIntReg），长度 1/2/4/8 字节。
    kFloat,   ///< IEEE-754 浮点寄存器（FloatReg），长度 4/8 字节。
    kString,  ///< 定长字符串寄存器（StringReg）。
};

/// @brief 节点值的特殊换算；默认是原值传递。
enum class NodeConversion {
    kNone,          ///< 原值。Float-over-IntReg（ExposureTime）按数值四舍五入。
    kGainDecibel,   ///< 增益：寄存器 raw ↔ dB，公式来自设备 XML 的 GainAbsVal_Float。
    kFrameRateHertz ///< 帧率：寄存器 raw = 帧率 × FpsUnit 寄存器，XML 的 AcqFrameRate 转换器。
};

/// @brief 枚举项（名字 ↔ 整数值）。
struct EnumEntry {
    std::string name;       ///< 枚举名，如 `BayerRG8`。
    std::int64_t value = 0; ///< 枚举值，如 0x01080009。
};

/**
 * @brief 一个 GenICam 节点的静态模型。
 *
 * 只包含「离线解析 XML 就能知道」的信息：地址、长度、访问权限、枚举、量程、
 * 换算方式。运行时的值由 `NodeAccess` 通过 `RegisterIo` 读写。
 */
struct NodeModel {
    std::string name;         ///< 节点名（唯一键）。
    std::string display_name; ///< DisplayName，缺省等于 name。
    std::string unit;         ///< Unit，如 `dB`、`us`。
    std::string description;  ///< Description/ToolTip，仅用于诊断。

    NodeKind kind = NodeKind::kInteger;
    RegisterType register_type = RegisterType::kInteger;
    NodeConversion conversion = NodeConversion::kNone;

    bool readable = true;          ///< AccessMode 允许读。
    bool writable = false;         ///< AccessMode 允许写。
    bool address_known = false;    ///< 地址是否已静态解析出来。
    std::uint64_t address = 0;     ///< 最终寄存器地址。
    std::uint32_t length = 4;      ///< 最终寄存器长度（字节）。
    bool is_signed = false;        ///< 整数寄存器的符号性。
    bool big_endian = false;       ///< 寄存器字节序（U3V 设备通常是小端）。
    std::string terminal_register; ///< 指针链尽头的寄存器节点名，便于诊断。

    /// @brief MaskedIntReg 的位段（LSB..MSB）；普通寄存器 masked=false。
    bool masked = false;
    std::uint8_t mask_lsb = 0;
    std::uint8_t mask_msb = 31;

    /// @brief 常量节点（`<Integer><Value>64</Value>`），没有寄存器地址。
    bool has_constant = false;
    std::int64_t constant = 0;

    /// @brief 静态 `<Min>`/`<Max>`（节点自身单位，可能是浮点）。
    bool has_min = false;
    double min_value = 0.0;
    bool has_max = false;
    double max_value = 0.0;
    bool has_increment = false;
    double increment = 1.0;

    /// @brief `<pMin>`/`<pMax>` 指向的可读寄存器，用于 Gain 写钳位。
    std::string min_register;
    std::string max_register;
    std::uint64_t min_register_address = 0;
    std::uint64_t max_register_address = 0;
    bool min_register_known = false;
    bool max_register_known = false;

    /// @brief 帧率换算用的 FpsUnit 寄存器（仅 kFrameRateHertz 有意义）。
    std::string scale_register;
    std::uint64_t scale_register_address = 0;
    std::uint32_t scale_register_length = 0;
    bool scale_register_known = false;

    /// @brief 帧率换算的固定比例（XML 公式里没有 pVariable 时，如 `FROM * 1000`）。
    bool frame_rate_fixed_scale_known = false;
    double frame_rate_fixed_scale = 0.0;

    /// @brief Gain 换算参数（kGainDecibel 专用）：dB = gain_slope × (raw - gain_offset)。
    bool gain_params_known = false;
    double gain_slope = 0.0;
    double gain_offset = 0.0;

    /**
     * @brief XML 声称需要换算、但公式参数无法静态推导时的原因。
     *
     * 非空时 `NodeAccess` 的读/写直接返回 kNotSupported，避免把原始码值
     * 静默当成物理量返回（P1-3：不得用默认常数兜底）。
     */
    std::string conversion_error;

    /// @brief `<CommandValue>`（命令节点专用）。
    std::int64_t command_value = 1;

    std::vector<EnumEntry> enum_entries; ///< 枚举项（仅 kEnumeration）。

    /// @brief 按名字找枚举项，不存在返回 nullptr。
    const EnumEntry* find_enum(std::string_view entry_name) const;
    /// @brief 按值找枚举项，不存在返回 nullptr。
    const EnumEntry* find_enum(std::int64_t value) const;
};

/// @brief 由一份 GenICam XML 建立的节点模型集合。
struct FeatureModel {
    std::vector<NodeModel> nodes;      ///< 节点表，按 XML 文档顺序。
    std::vector<std::string> warnings; ///< 解析告警（地址无法静态解析等），有上限。
    std::string device_model;          ///< DeviceModelName 常量（若 XML 提供）。

    /// @brief 按名字查找节点，不存在返回 nullptr。
    const NodeModel* find(std::string_view name) const;
};

/**
 * @brief 从 GenICam RegisterDescription XML 构建节点模型。
 *
 * 解析策略：
 * - 只索引 GenICam 认识的节点标签，`EnumEntry`/`pVariable` 等子元素不会
 *   覆盖同名节点（Hikrobot XML 里枚举项与 Float Gain 同名）；
 * - 地址支持 `Address` 直接值、`pValue` 指针链、`pAddress` 多段求和，
 *   以及 `IntSwissKnife` 的整数公式（如 Width 的 `INDEX * 4`）；
 * - 无法静态解析地址的节点保留在模型里（`address_known=false`），
 *   记一条告警，不阻断整份 XML。
 *
 * @param root `parse_xml()` 返回的根元素，必须是 `RegisterDescription`。
 * @return 节点模型；根元素不对或没有任何节点时返回 `kInvalidArgument`。
 */
Result<FeatureModel> build_feature_model(const XmlElement& root);

} // namespace diesel::platform::driver::hikvision::u3v

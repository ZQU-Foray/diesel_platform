#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "diesel/platform/result/result.hpp"
#include "hikvision/u3v/register_io.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief ABRM（Advanced Boot Register Map）字段表与读取实现。
 *
 * ABRM 位于 U3VCP 地址 0x0，是唯一保证可读的区域，用来自描述设备身份与引导
 * 其它区域（manifest 表、SBRM）。字段布局来自 USB3 Vision 1.0 §7.2 与 GenCP 1.1
 * 表 6-1；本仓以实测值校准（`.dsh-tmp/usb3-probe/REPORT.md` §4、t2 交叉验证）：
 *
 * | 字段 | 地址 | 宽度 | 实测（MV-CS016-10UC） |
 * |------|------|------|------------------------|
 * | GenCP Version | 0x0 | 4 B | 0x00010001（高 16 位 Major、低 16 位 Minor → 1.1） |
 * | Model Name | 0x44 | 64 B | "MV-CS016-10UC" |
 * | Family Name | 0x84 | 64 B | 回 0x8003（未实现） |
 * | Serial Number | 0x144 | 64 B | "DB2967158" |
 * | Max Device Response Time | 0x1CC | 4 B | 300 ms |
 * | Manifest Table Address | 0x1D0 | 8 B | 0x60000 |
 * | SBRM Address | 0x1D8 | 8 B | 0x50000 |
 * | Heartbeat Timeout | 0x1E8 | 4 B | 回 0x8003（未实现） |
 *
 * 注意 FamilyName/HeartbeatTimeout 在消费级机型上未实现是正常现象：`read_abrm()`
 * 把这类可选字段记入 `AbrmFields::unreadable_fields` 而不让整次读取失败，
 * 只有身份关键字段缺失才返回可读错误。
 */

/// @brief ABRM 起始地址（GenCP 规定为 0）。
inline constexpr std::uint64_t kAbrmBaseAddress = 0x0;
/// @brief GenCP Version 字段地址与宽度。
inline constexpr std::uint64_t kAbrmGencpVersionAddress = 0x0;
inline constexpr std::uint16_t kAbrmGencpVersionSize = 4;
/// @brief Model Name 字段：64 B 定长 ASCII，尾部 NUL 填充。
inline constexpr std::uint64_t kAbrmModelNameAddress = 0x44;
inline constexpr std::uint16_t kAbrmModelNameSize = 64;
/// @brief Family Name 字段；部分机型未实现。
inline constexpr std::uint64_t kAbrmFamilyNameAddress = 0x84;
inline constexpr std::uint16_t kAbrmFamilyNameSize = 64;
/// @brief Serial Number 字段：64 B 定长 ASCII。
inline constexpr std::uint64_t kAbrmSerialNumberAddress = 0x144;
inline constexpr std::uint16_t kAbrmSerialNumberSize = 64;
/// @brief 设备最大响应时间（毫秒）；传输层据此推导单次事务超时。
inline constexpr std::uint64_t kAbrmResponseTimeAddress = 0x1cc;
inline constexpr std::uint16_t kAbrmResponseTimeSize = 4;
/// @brief manifest 表地址字段（8 B 小端）。
inline constexpr std::uint64_t kAbrmManifestAddressAddress = 0x1d0;
inline constexpr std::uint16_t kAbrmManifestAddressSize = 8;
/// @brief SBRM 地址字段（8 B 小端）。
inline constexpr std::uint64_t kAbrmSbrmAddressAddress = 0x1d8;
inline constexpr std::uint16_t kAbrmSbrmAddressSize = 8;
/// @brief 心跳超时字段（4 B 毫秒）；部分机型未实现。
inline constexpr std::uint64_t kAbrmHeartbeatTimeoutAddress = 0x1e8;
inline constexpr std::uint16_t kAbrmHeartbeatTimeoutSize = 4;

/// @brief 设备响应时间缺省值（毫秒），来自 MV-CS016-10UC 实测 0x1CC 的读数。
inline constexpr std::uint32_t kDefaultResponseTimeMs = 300;
/// @brief MV-CS016-10UC 实测 manifest 表地址；测试与无 ABRM 指针时作为回退。
inline constexpr std::uint64_t kDefaultManifestAddress = 0x60000;
/// @brief MV-CS016-10UC 实测 SBRM 地址；其它机型可能为 0（无 SBRM）。
inline constexpr std::uint64_t kDefaultSbrmAddress = 0x50000;

/// @brief ABRM 字段标识；`read_abrm()` 按它决定如何解码。
enum class AbrmFieldId {
    kGencpVersion,
    kModelName,
    kFamilyName,
    kSerialNumber,
    kResponseTime,
    kManifestAddress,
    kSbrmAddress,
    kHeartbeatTimeout,
};

/// @brief 一项 ABRM 字段的静态描述。
struct AbrmFieldSpec {
    /// @brief 英文字段名（日志用，与 USB3 Vision 规范一致）。
    const char* name;
    /// @brief 中文字段名（错误信息用）。
    const char* chinese_name;
    AbrmFieldId id;
    std::uint64_t address;
    std::uint16_t size;
    /// @brief 身份关键字段：读取失败让 `read_abrm()` 返回错误。
    bool required;
};

/// @brief ABRM 字段表长度。
inline constexpr std::size_t kAbrmFieldCount = 8;

/// @brief 返回指向静态字段表的指针，元素个数为 `kAbrmFieldCount`。
const AbrmFieldSpec* abrm_fields() noexcept;

/// @brief 按字段标识取描述；未知标识返回 nullptr。
const AbrmFieldSpec* find_abrm_field(AbrmFieldId id) noexcept;

/// @brief ABRM 读取结果。
struct AbrmFields {
    /// @brief GenCP 版本原始值，如 0x00010001。
    std::uint32_t gencp_version = 0;
    /// @brief Model Name，已去除尾部 NUL 与空格。
    std::string model_name;
    /// @brief Family Name；设备未实现时为空。
    std::string family_name;
    /// @brief Serial Number。
    std::string serial_number;
    /// @brief 设备最大响应时间（毫秒）。
    std::uint32_t response_time_ms = kDefaultResponseTimeMs;
    /// @brief manifest 表地址；不可读时保留标定回退值 `kDefaultManifestAddress`。
    std::uint64_t manifest_address = 0;
    /// @brief SBRM 地址；不可读时保留标定回退值 `kDefaultSbrmAddress`。
    std::uint64_t sbrm_address = 0;
    /// @brief 心跳超时（毫秒）；未实现时为 0。
    std::uint32_t heartbeat_timeout_ms = 0;
    /// @brief 读取失败但允许继续的可选字段名，如 "FamilyName（0x84）"。
    std::vector<std::string> unreadable_fields;
};

/**
 * @brief 读取整张 ABRM 字段表。
 *
 * 必需字段（GenCP 版本、ModelName、SerialNumber）读取失败时返回可读中文错误，
 * 错误码取设备状态分类（不支持/权限/一般错误），`vendor_code` 保留原始 U3VCP
 * 状态码；可选字段（FamilyName、manifest/SBRM 地址、HeartbeatTimeout、AccessMode）
 * 失败只记录进 `AbrmFields::unreadable_fields`，并保留标定回退值（见
 * `kDefaultManifestAddress` / `kDefaultSbrmAddress` / `kDefaultResponseTimeMs`）。
 *
 * @param io 寄存器读写接缝；真机为 `LibusbRegisterIo`，单测为内存映射伪实现。
 */
Result<AbrmFields> read_abrm(RegisterIo& io);

/// @brief 把 GenCP 版本值格式化为 "major.minor"（高 16 位 Major、低 16 位 Minor），
///        如 0x00010001 → "1.1"、0x00020003 → "2.3"。
std::string gencp_version_string(std::uint32_t version);

/// @brief 最低支持的 GenCP 版本（1.1）；更老的设备不支持 READ/WRITE 语义。
inline constexpr std::uint32_t kMinGencpVersion = 0x00010001;

/// @brief 判断设备 GenCP 版本是否满足本实现要求。
bool gencp_version_supported(std::uint32_t version) noexcept;

} // namespace diesel::platform::driver::hikvision::u3v

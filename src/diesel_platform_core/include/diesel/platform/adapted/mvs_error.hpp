#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::adapted {

/**
 * @brief MVS 错误码的本地副本。
 *
 * 刻意不 include `MvErrorDefine.h`：厂商码到平台错误码的翻译属于 Adapted 层，
 * 必须能在没装 MVS SDK 的机器上验证。数值来源 `MvErrorDefine.h`（SDK V4.8.0.3），
 * 只收录驱动会遇到的码。
 *
 * 收录范围 = SDK 手册错误码表中确实存在的码。`MV_E_NULLPTR`、
 * `MV_E_IMAGE_NOT_COMPLETE`、`MV_E_IMAGE_PART_MISSING` 在 `MvErrorDefine.h`
 * （SDK V4.8.0.3）与手册错误码表中都查不到，既无定义也无数值，因此**不收录**：
 * 不猜数值，也不给它们建常量。若 SDK 实际返回这类码，走 `map_mvs_error` 的
 * 默认分支归一为 `kSdkError`，`vendor_code` 仍按位保存原始码，诊断不受影响。
 * 将来拿到确凿数值时再补常量与映射，不得凭印象填。
 */
namespace mvs_error {

inline constexpr std::uint32_t kHandle = 0x80000000U;         // MV_E_HANDLE
inline constexpr std::uint32_t kSupport = 0x80000001U;        // MV_E_SUPPORT
inline constexpr std::uint32_t kBufOver = 0x80000002U;        // MV_E_BUFOVER
inline constexpr std::uint32_t kParameter = 0x80000004U;      // MV_E_PARAMETER
inline constexpr std::uint32_t kResource = 0x80000006U;       // MV_E_RESOURCE
inline constexpr std::uint32_t kNoData = 0x80000007U;         // MV_E_NODATA
inline constexpr std::uint32_t kNoEnoughBuf = 0x8000000AU;    // MV_E_NOENOUGH_BUF
inline constexpr std::uint32_t kAbnormalImage = 0x8000000BU;  // MV_E_ABNORMAL_IMAGE
inline constexpr std::uint32_t kLoadLibrary = 0x8000000CU;    // MV_E_LOAD_LIBRARY
inline constexpr std::uint32_t kGcArgument = 0x80000101U;     // MV_E_GC_ARGUMENT
inline constexpr std::uint32_t kGcTimeout = 0x80000107U;      // MV_E_GC_TIMEOUT
inline constexpr std::uint32_t kNotImplemented = 0x80000200U; // MV_E_NOT_IMPLEMENTED
inline constexpr std::uint32_t kAccessDenied = 0x80000203U;   // MV_E_ACCESS_DENIED
inline constexpr std::uint32_t kBusy = 0x80000204U;           // MV_E_BUSY
inline constexpr std::uint32_t kUdpRecvData = 0x80000214U;    // MV_E_UDP_RECV_DATA

} // namespace mvs_error

/**
 * @brief MVS 原始错误码 → 平台错误码。
 *
 * 映射表见 `docs/driver_hikvision.md` §8；未列出的码一律 `kSdkError`。
 *
 * @param code MVS SDK 返回的原始码（`MV_E_*`）。
 * @return 对应的平台错误码。
 */
ErrorCode map_mvs_error(std::uint32_t code) noexcept;

/**
 * @brief 构造错误，`vendor_code` 按位保真保存 MVS 原始码。
 *
 * `MV_E_*` 都在 `0x8000_xxxx`，转 int32 会变成负数；诊断时按 uint32 打印。
 *
 * @param code 平台错误码。
 * @param message 人类可读的描述。
 * @param vendor_code MVS 原始码，按位模式保存，不做饱和或截断。
 * @return 构造好的错误对象。
 */
Error make_mvs_error(ErrorCode code, std::string message, std::uint32_t vendor_code);

/**
 * @brief 便捷包装：由上下文与 MVS 原始码直接构造 `Error`。
 *
 * 消息形如 `"MV_CC_OpenDevice 失败: 0x80000214"`，错误码经 `map_mvs_error` 归一。
 *
 * @param context 出错的 SDK 调用名（如 `MV_CC_OpenDevice`）。
 * @param code MVS SDK 返回的原始码。
 * @return 构造好的错误对象。
 */
Error mvs_failure(std::string_view context, std::uint32_t code);

} // namespace diesel::platform::adapted
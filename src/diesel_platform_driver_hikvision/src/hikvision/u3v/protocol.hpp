#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "diesel/platform/result/result.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief USB3 Vision 控制协议（U3VCP）常量与编解码。
 *
 * 帧格式（全部小端，USB3 Vision 1.0 §6.2 / GenCP 1.1）：
 *
 * | 偏移 | 宽度 | 请求（CMD） | 应答（ACK） |
 * |------|------|-------------|-------------|
 * | 0    | 4 B  | magic 0x43563355 | magic 0x43563355 |
 * | 4    | 2 B  | field：bit14 ACK_REQUEST、bit15 RESEND | field：status 状态码 |
 * | 6    | 2 B  | command 命令码 | command 应答码 |
 * | 8    | 2 B  | size：payload 字节数 | size：payload 字节数 |
 * | 10   | 2 B  | id：请求 id | id：回显请求 id |
 * | 12   | n B  | payload | payload |
 *
 * 注意两处实测易错点（`.dsh-tmp/usb3-verify/REPORT.md` §3.1）：
 * - 头是 **12 B**，不是 GigE Vision 的 8 B；
 * - ACK 的 status 在 **offset 4**（与请求的 field 同位置），offset 6 才是 command。
 *
 * 命令 payload：
 * - READ_MEMORY_CMD：u64 address + u16 reserved + u16 size（固定 12 B）；
 * - WRITE_MEMORY_CMD：u64 address + size 字节数据；
 * - READ_MEMORY_ACK：size 字节数据；
 * - WRITE_MEMORY_ACK：u16 reserved + u16 bytes_written；
 * - PENDING_ACK：u16 reserved + u16 timeout_ms。
 *
 * 本层只做字节级编解码与状态语义，不碰 USB；传输层见 `transport.hpp`。
 */

/// @brief U3VCP 帧头魔数；内存字节序为 'U''3''V''C'（55 33 56 43）。
inline constexpr std::uint32_t kMagic = 0x43563355;
/// @brief 事件通道帧魔数；控制通道收到它说明读错了通道。
inline constexpr std::uint32_t kEventMagic = 0x45563355;
/// @brief 固定帧头长度：magic(4) + field(2) + command(2) + size(2) + id(2)。
inline constexpr std::size_t kHeaderSize = 12;
/// @brief 请求 field 的 bit14：要求设备回 ACK；每条命令都必须置位。
inline constexpr std::uint16_t kFlagRequestAck = 1u << 14;
/// @brief 请求 field 的 bit15：重发标志；本实现不主动置位。
inline constexpr std::uint16_t kFlagResend = 1u << 15;
/// @brief size 字段是 u16，单帧 payload 硬上限。
inline constexpr std::uint16_t kMaxPayloadSize = 0xffff;
/// @brief READ_MEMORY_CMD 的 payload 固定长度：u64 地址 + u16 保留 + u16 长度。
inline constexpr std::uint16_t kReadCommandPayloadSize = 12;
/// @brief WRITE_MEMORY_CMD payload 中地址之后的数据区起点（u64 地址 = 8 B）。
inline constexpr std::uint16_t kWriteCommandAddressSize = 8;
/// @brief WRITE_MEMORY_ACK payload 长度：u16 保留 + u16 bytes_written。
inline constexpr std::uint16_t kWriteAckPayloadSize = 4;
/// @brief 请求 id 有效范围：1..0xfffe；0 与 0xffff 保留（同 Aravis 做法）。
inline constexpr std::uint16_t kFirstRequestId = 0x2000;
/// @brief 连续超时判定 wedge 的阈值；达到阈值后的提示见 `WedgeDetector::hint()`。
inline constexpr unsigned kConsecutiveTimeoutLimit = 3;

/// @brief U3VCP 命令码（USB3 Vision 1.0 表 6-1）。
enum class Command : std::uint16_t {
    /// @brief 读寄存器请求。
    kReadMemoryCmd = 0x0800,
    /// @brief 读寄存器应答。
    kReadMemoryAck = 0x0801,
    /// @brief 写寄存器请求。
    kWriteMemoryCmd = 0x0802,
    /// @brief 写寄存器应答。
    kWriteMemoryAck = 0x0803,
    /// @brief 设备暂时不能完成请求，稍后回正式 ACK。
    kPendingAck = 0x0805,
    /// @brief 事件通道命令（控制通道不处理）。
    kEventCmd = 0x0c00,
    /// @brief 事件通道应答（控制通道不处理）。
    kEventAck = 0x0c01,
};

/**
 * @brief U3VCP / GenCP 状态码。
 *
 * 数值来自 USB3 Vision 1.0 §6.3 与 GenCP 1.1 §5.3；设备只实现其中一个子集
 * （MV-CS016-10UC 的 FamilyName/HeartbeatTimeout 等字段会回 `kInvalidAddress`）。
 */
enum class Status : std::uint16_t {
    kSuccess = 0x0000,
    kNotImplemented = 0x8001,
    kInvalidParameter = 0x8002,
    /// @brief 地址无效或该地址未实现；实测设备用它在未实现字段上回错。
    kInvalidAddress = 0x8003,
    kWriteProtect = 0x8004,
    kBadAlignment = 0x8005,
    kAccessDenied = 0x8006,
    kBusy = 0x8007,
    kMsgTimeout = 0x800b,
    kInvalidHeader = 0x800e,
    kWrongConfig = 0x800f,
    kError = 0x8fff,
    kResendNotSupported = 0xa001,
    kDsiEndpointHalted = 0xa002,
    kSiPayloadSizeNotAligned = 0xa003,
    kSiRegistersInconsistent = 0xa004,
    kDataDiscarded = 0xa100,
    kDataOverrun = 0xa101,
};

/// @brief 状态码的语义分类；上层据此决定提示文案与重试策略。
enum class StatusCategory {
    /// @brief 成功（0x0000）。
    kSuccess,
    /// @brief 设备不支持：命令未实现、地址未实现、不支持重发。
    kUnsupported,
    /// @brief 权限/保护类：写保护、访问权限不足。
    kPermission,
    /// @brief 其它设备错误：参数、对齐、忙、超时、内部错误等。
    kGeneralError,
};

/// @brief 12 B U3VCP 帧头的解析结果。
struct Header {
    std::uint32_t magic = 0;
    std::uint16_t field = 0;
    std::uint16_t command = 0;
    std::uint16_t size = 0;
    std::uint16_t id = 0;
};

/// @brief 解出的完整帧；`payload` 长度恒等于 `header.size`。
struct Frame {
    Header header;
    std::vector<std::uint8_t> payload;
};

/**
 * @brief 解析 12 B 帧头。
 * @param data 指向帧首字节，长度至少 `kHeaderSize`。
 * @param size 实收字节数。
 * @return 成功返回头；不足 12 B 返回 `kInternal` 与可读中文错误。
 */
Result<Header> decode_header(const std::uint8_t* data, std::size_t size);

/**
 * @brief 解析一整帧（头 + payload）。
 *
 * 校验 magic、长度下界与 size 字段是否与实收字节一致；事件通道 magic 会被
 * 明确拒绝，提示「读错通道」而不是笼统的坏魔数。
 */
Result<Frame> decode_frame(const std::uint8_t* data, std::size_t size);

/**
 * @brief 校验一帧 ACK 是否对应当前请求。
 *
 * 依次检查：命令码是否为期望的 ACK、id 是否与请求一致、status 是否成功。
 * 用于单测与不需要「丢弃重收」语义的调用方；传输层为了处理 PENDING 与
 * 过期 ACK，自己解码并做更细的分支。
 *
 * @param ack 已解码的帧。
 * @param expected_id 请求帧的 id。
 * @param expected_command 期望的应答命令码。
 */
Result<void> validate_ack(const Frame& ack, std::uint16_t expected_id, Command expected_command);

/**
 * @brief 组 READ_MEMORY_CMD 帧。
 * @param address 64 位寄存器地址。
 * @param size 读取字节数，取值 [1, 0xffff]；单次事务上限由传输层另行约束。
 * @param id 请求 id，应来自 `next_request_id()`。
 */
Result<std::vector<std::uint8_t>> encode_read_command(std::uint64_t address, std::uint16_t size,
                                                      std::uint16_t id);

/**
 * @brief 组 WRITE_MEMORY_CMD 帧。
 * @param address 64 位寄存器地址。
 * @param data 待写数据，长度 [1, 0xffff - 8]。
 * @param size 待写字节数。
 * @param id 请求 id。
 */
Result<std::vector<std::uint8_t>> encode_write_command(std::uint64_t address,
                                                       const std::uint8_t* data, std::size_t size,
                                                       std::uint16_t id);

/**
 * @brief 组一帧 ACK；供伪设备与离线单测使用。
 * @param command 应答命令码（如 `Command::kReadMemoryAck`）。
 * @param field 写入 offset 4 的字段；ACK 语义下是 status。
 * @param id 回显的请求 id。
 * @param payload 应答 payload，可为空；长度不得超过 0xffff。
 * @param payload_size payload 字节数。
 * @return 组好的帧；`payload_size > 0xffff` 返回 `kFrameTooLarge`，`payload` 为空但长度
 *         非零返回 `kInvalidArgument`（不再静默截断）。
 */
Result<std::vector<std::uint8_t>> encode_ack(Command command, std::uint16_t field, std::uint16_t id,
                                             const std::uint8_t* payload = nullptr,
                                             std::size_t payload_size = 0);

/**
 * @brief 组 PENDING_ACK 帧。
 * @param timeout_ms 设备承诺的额外等待时间（毫秒）。
 * @param id 回显的请求 id。
 */
std::vector<std::uint8_t> encode_pending_ack(std::uint16_t timeout_ms, std::uint16_t id);

/// @brief 命令码名称（英文常量名，供日志）；未知返回 "UNKNOWN"。
const char* command_name(Command command) noexcept;

/// @brief 状态码名称（英文常量名，供日志）；未知返回 "UNKNOWN"。
const char* status_name(Status status) noexcept;

/**
 * @brief 状态码的可读中文描述。
 *
 * 例：`0x8003` → 「地址无效或该寄存器未实现」。未知状态码返回带十六进制值的
 * 通用描述，保证现场日志能直接看到原始码。
 */
std::string status_message(std::uint16_t status);

/// @brief 状态码分类；未知码归入 `kGeneralError`。
StatusCategory categorize_status(std::uint16_t status) noexcept;

/// @brief 分类名称（英文，供日志）。
const char* status_category_name(StatusCategory category) noexcept;

/// @brief 状态码映射到平台错误码；成功返回 `ErrorCode::kOk`。
ErrorCode error_code_for_status(std::uint16_t status) noexcept;

/**
 * @brief 构造带上下文的状态错误。
 *
 * 文案形如：`读取 ABRM ModelName（0x44）失败：设备返回状态 0x8003（地址无效…）`。
 * `vendor_code` 保存原始状态码，便于诊断与上层分类。
 *
 * @param status 设备返回的 16 位状态码。
 * @param context 出错动作的中文描述（含地址/字段名）。
 */
Error make_status_error(std::uint16_t status, std::string_view context);

/// @brief 是否为请求类命令码（0x0800/0x0802/0x0c00）；用于识别反向端点回环。
bool is_command_code(std::uint16_t command) noexcept;

/// @brief 是否为应答类命令码（0x0801/0x0803/0x0805/0x0c01）。
bool is_acknowledge_code(std::uint16_t command) noexcept;

/// @brief 生成下一条请求 id：1..0xfffe 循环，跳过 0 与 0xffff。
std::uint16_t next_request_id(std::uint16_t id) noexcept;

/**
 * @brief 把一次逻辑传输切成多个单次事务的 payload 长度。
 *
 * 除最后一片外都按 4 B 对齐（U3V 要求传输地址 4 B 对齐，实测设备对未对齐
 * READ 回 `0x8005`）。`total == 0` 返回空列表。
 *
 * @param total 总字节数。
 * @param max_payload 单次事务上限（本仓取 1500，见 `transport.hpp`）。
 */
std::vector<std::uint32_t> plan_chunks(std::uint32_t total, std::uint32_t max_payload);

/**
 * @brief 连续超时检测：判断设备是否进入 wedge 状态。
 *
 * 判据是「连续 kConsecutiveTimeoutLimit 次事务超时」。传输层把连续超时计数交给
 * 本类，达到阈值后在错误文案里给出 reset/clear_halt/drain 无效后的断电重连建议。
 * 注意：连续超时只能说明「链路无响应」，不足以断定设备固件缺陷；本仓早期文档曾
 * 把它归因于「单次 READ ≥ 2048 B」，该归因已被真机复核否定（见 `transport.hpp`
 * 类注释的实测记录）。
 */
class WedgeDetector {
  public:
    /// @brief 用给定阈值构造；阈值 0 视作 1，避免永远不触发。
    explicit WedgeDetector(unsigned consecutive_timeout_limit = kConsecutiveTimeoutLimit) noexcept;

    /// @brief 一次事务成功：清零连续超时计数。
    void record_success() noexcept;

    /// @brief 一次事务超时：累加连续超时计数。
    void record_timeout() noexcept;

    /// @brief 当前连续超时次数。
    unsigned consecutive_timeouts() const noexcept;

    /// @brief 是否已达到 wedge 判定阈值。
    bool wedged() const noexcept;

    /// @brief wedge 提示文案；未判定 wedge 时返回空串。
    std::string hint() const;

  private:
    unsigned limit_ = kConsecutiveTimeoutLimit;
    unsigned consecutive_timeouts_ = 0;
};

/// @brief 十六进制转储，便于日志定位组帧问题；`max_bytes` 之后以省略号截断。
std::string hex_dump(const std::uint8_t* data, std::size_t size, std::size_t max_bytes = 64);

/// @brief 小端读取 u16。
inline std::uint16_t load_u16_le(const std::uint8_t* data) noexcept {
    return static_cast<std::uint16_t>(data[0]) |
           static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[1]) << 8);
}

/// @brief 小端读取 u32。
inline std::uint32_t load_u32_le(const std::uint8_t* data) noexcept {
    return static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8) |
           (static_cast<std::uint32_t>(data[2]) << 16) |
           (static_cast<std::uint32_t>(data[3]) << 24);
}

/// @brief 小端读取 u64。
inline std::uint64_t load_u64_le(const std::uint8_t* data) noexcept {
    return static_cast<std::uint64_t>(load_u32_le(data)) |
           (static_cast<std::uint64_t>(load_u32_le(data + 4)) << 32);
}

/// @brief 小端写入 u16。
inline void store_u16_le(std::uint8_t* data, std::uint16_t value) noexcept {
    data[0] = static_cast<std::uint8_t>(value & 0xff);
    data[1] = static_cast<std::uint8_t>((value >> 8) & 0xff);
}

/// @brief 小端写入 u32。
inline void store_u32_le(std::uint8_t* data, std::uint32_t value) noexcept {
    data[0] = static_cast<std::uint8_t>(value & 0xff);
    data[1] = static_cast<std::uint8_t>((value >> 8) & 0xff);
    data[2] = static_cast<std::uint8_t>((value >> 16) & 0xff);
    data[3] = static_cast<std::uint8_t>((value >> 24) & 0xff);
}

/// @brief 小端写入 u64。
inline void store_u64_le(std::uint8_t* data, std::uint64_t value) noexcept {
    store_u32_le(data, static_cast<std::uint32_t>(value & 0xffffffffu));
    store_u32_le(data + 4, static_cast<std::uint32_t>(value >> 32));
}

} // namespace diesel::platform::driver::hikvision::u3v

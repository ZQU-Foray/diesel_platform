#include "hikvision/u3v/protocol.hpp"

#include <array>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "diesel/platform/result/error.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

std::string format_hex(std::uint64_t value, int width) {
    std::array<char, 32> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "0x%0*llx", width,
                  static_cast<unsigned long long>(value));
    return std::string(buffer.data());
}

std::string hex16(std::uint16_t value) {
    return format_hex(value, 4);
}

std::string hex32(std::uint32_t value) {
    return format_hex(value, 8);
}

std::string hex64(std::uint64_t value) {
    return format_hex(value, 16);
}

/// 把 12 B 头写入 `out` 的起始位置；调用方保证容量。
void write_header(std::uint8_t* out, std::uint16_t field, std::uint16_t command, std::uint16_t size,
                  std::uint16_t id) noexcept {
    store_u32_le(out, kMagic);
    store_u16_le(out + 4, field);
    store_u16_le(out + 6, command);
    store_u16_le(out + 8, size);
    store_u16_le(out + 10, id);
}

} // namespace

Result<Header> decode_header(const std::uint8_t* data, std::size_t size) {
    if (data == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "解码 U3VCP 帧头失败：数据指针为空");
    }
    if (size < kHeaderSize) {
        return make_error(ErrorCode::kInternal, "解码 U3VCP 帧头失败：实收 " +
                                                    std::to_string(size) + " B，不足固定头长度 " +
                                                    std::to_string(kHeaderSize) + " B");
    }

    Header header;
    header.magic = load_u32_le(data);
    header.field = load_u16_le(data + 4);
    header.command = load_u16_le(data + 6);
    header.size = load_u16_le(data + 8);
    header.id = load_u16_le(data + 10);
    if (header.magic != kMagic) {
        return make_error(ErrorCode::kInternal, "U3VCP 帧头魔数错误：收到 " + hex32(header.magic) +
                                                    "，期望 " + hex32(kMagic) +
                                                    "（小端字节序 'U3VC'）");
    }
    return header;
}

Result<Frame> decode_frame(const std::uint8_t* data, std::size_t size) {
    if (data == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "解码 U3VCP 帧失败：数据指针为空");
    }
    if (size < kHeaderSize) {
        return make_error(ErrorCode::kInternal, "解码 U3VCP 帧失败：实收 " + std::to_string(size) +
                                                    " B，不足固定头长度 " +
                                                    std::to_string(kHeaderSize) + " B");
    }

    const std::uint32_t magic = load_u32_le(data);
    if (magic == kEventMagic) {
        return make_error(ErrorCode::kInternal, "收到事件通道帧（magic " + hex32(kEventMagic) +
                                                    "），控制通道只接受 " + hex32(kMagic));
    }

    auto header_result = decode_header(data, size);
    if (!header_result.ok()) {
        return header_result.error();
    }
    const Header header = header_result.value();
    const std::size_t available = size - kHeaderSize;
    if (header.size > available) {
        return make_error(ErrorCode::kInternal,
                          "U3VCP 帧不完整：头声明 payload " + std::to_string(header.size) +
                              " B，实收只有 " + std::to_string(available) + " B（头 id " +
                              hex16(header.id) + "，命令 " +
                              command_name(static_cast<Command>(header.command)) + "）");
    }
    if (header.size < available) {
        // 实收比头声明的多：说明帧边界已错位（粘连了下一帧尾部或上一帧残留），
        // 静默丢弃剩余字节会让失步一直藏到下一次超时，因此这里显式拒绝。
        return make_error(ErrorCode::kFrameTooLarge,
                          "U3VCP 帧尾有多余字节：头声明 payload " + std::to_string(header.size) +
                              " B，实收 " + std::to_string(available) + " B（头 id " +
                              hex16(header.id) + "，命令 " +
                              command_name(static_cast<Command>(header.command)) + "）");
    }

    Frame frame;
    frame.header = header;
    frame.payload.assign(data + kHeaderSize, data + kHeaderSize + header.size);
    return frame;
}

Result<void> validate_ack(const Frame& ack, std::uint16_t expected_id, Command expected_command) {
    const std::uint16_t status = ack.header.field;
    if (ack.header.command != static_cast<std::uint16_t>(expected_command)) {
        return make_error(ErrorCode::kInternal,
                          "ACK 命令码不匹配：收到 " + hex16(ack.header.command) + "（" +
                              command_name(static_cast<Command>(ack.header.command)) + "），期望 " +
                              hex16(static_cast<std::uint16_t>(expected_command)) + "（" +
                              command_name(expected_command) + "）");
    }
    if (ack.header.id != expected_id) {
        return make_error(ErrorCode::kInternal, "ACK id 不匹配：收到 " + hex16(ack.header.id) +
                                                    "，期望 " + hex16(expected_id));
    }
    if (status != static_cast<std::uint16_t>(Status::kSuccess)) {
        return make_status_error(status, "U3VCP 请求");
    }
    return Result<void>::success();
}

Result<std::vector<std::uint8_t>> encode_read_command(std::uint64_t address, std::uint16_t size,
                                                      std::uint16_t id) {
    if (size == 0) {
        return make_error(ErrorCode::kInvalidArgument,
                          "组 READ_MEMORY_CMD 失败：读取长度不能为 0（地址 " + hex64(address) +
                              "）");
    }

    std::vector<std::uint8_t> frame(kHeaderSize + kReadCommandPayloadSize, 0);
    write_header(frame.data(), kFlagRequestAck, static_cast<std::uint16_t>(Command::kReadMemoryCmd),
                 kReadCommandPayloadSize, id);
    store_u64_le(frame.data() + kHeaderSize, address);
    // offset 8..9 是保留字段，按 GenCP 规定写 0；offset 10..11 是读取长度。
    store_u16_le(frame.data() + kHeaderSize + 10, size);
    return frame;
}

Result<std::vector<std::uint8_t>> encode_write_command(std::uint64_t address,
                                                       const std::uint8_t* data, std::size_t size,
                                                       std::uint16_t id) {
    if (size == 0) {
        return make_error(ErrorCode::kInvalidArgument,
                          "组 WRITE_MEMORY_CMD 失败：写入长度不能为 0（地址 " + hex64(address) +
                              "）");
    }
    if (data == nullptr) {
        return make_error(ErrorCode::kInvalidArgument,
                          "组 WRITE_MEMORY_CMD 失败：数据指针为空（地址 " + hex64(address) + "）");
    }
    if (size > static_cast<std::size_t>(kMaxPayloadSize) - kWriteCommandAddressSize) {
        return make_error(ErrorCode::kFrameTooLarge,
                          "组 WRITE_MEMORY_CMD 失败：写入 " + std::to_string(size) +
                              " B 超过单帧上限 " +
                              std::to_string(kMaxPayloadSize - kWriteCommandAddressSize) +
                              " B（地址 " + hex64(address) + "）");
    }

    const auto payload_size = static_cast<std::uint16_t>(kWriteCommandAddressSize + size);
    std::vector<std::uint8_t> frame(kHeaderSize + payload_size, 0);
    write_header(frame.data(), kFlagRequestAck,
                 static_cast<std::uint16_t>(Command::kWriteMemoryCmd), payload_size, id);
    store_u64_le(frame.data() + kHeaderSize, address);
    std::memcpy(frame.data() + kHeaderSize + kWriteCommandAddressSize, data, size);
    return frame;
}

Result<std::vector<std::uint8_t>> encode_ack(Command command, std::uint16_t field, std::uint16_t id,
                                             const std::uint8_t* payload,
                                             std::size_t payload_size) {
    if (payload_size > kMaxPayloadSize) {
        // 不再静默截断：截断后的帧会让收帧方按头上的长度等待到超时，故障点被推迟。
        return make_error(ErrorCode::kFrameTooLarge,
                          "组 ACK 失败：payload " + std::to_string(payload_size) +
                              " B 超过单帧上限 " + std::to_string(kMaxPayloadSize) + " B（命令 " +
                              command_name(command) + "，id " + hex16(id) + "）");
    }
    if (payload == nullptr && payload_size > 0) {
        return make_error(ErrorCode::kInvalidArgument, "组 ACK 失败：payload 指针为空但长度非零（" +
                                                           std::to_string(payload_size) +
                                                           " B，命令 " + command_name(command) +
                                                           "）");
    }
    const auto size = static_cast<std::uint16_t>(payload_size);
    std::vector<std::uint8_t> frame(kHeaderSize + size, 0);
    write_header(frame.data(), field, static_cast<std::uint16_t>(command), size, id);
    if (payload != nullptr && size > 0) {
        std::memcpy(frame.data() + kHeaderSize, payload, size);
    }
    return frame;
}

std::vector<std::uint8_t> encode_pending_ack(std::uint16_t timeout_ms, std::uint16_t id) {
    std::vector<std::uint8_t> frame(kHeaderSize + 4, 0);
    // field 位置在 ACK 语义下是 status；PENDING 固定为 0x0000。
    write_header(frame.data(), static_cast<std::uint16_t>(Status::kSuccess),
                 static_cast<std::uint16_t>(Command::kPendingAck), 4, id);
    store_u16_le(frame.data() + kHeaderSize, 0);
    store_u16_le(frame.data() + kHeaderSize + 2, timeout_ms);
    return frame;
}

const char* command_name(Command command) noexcept {
    switch (command) {
    case Command::kReadMemoryCmd:
        return "READ_MEMORY_CMD";
    case Command::kReadMemoryAck:
        return "READ_MEMORY_ACK";
    case Command::kWriteMemoryCmd:
        return "WRITE_MEMORY_CMD";
    case Command::kWriteMemoryAck:
        return "WRITE_MEMORY_ACK";
    case Command::kPendingAck:
        return "PENDING_ACK";
    case Command::kEventCmd:
        return "EVENT_CMD";
    case Command::kEventAck:
        return "EVENT_ACK";
    }
    return "UNKNOWN";
}

const char* status_name(Status status) noexcept {
    switch (status) {
    case Status::kSuccess:
        return "SUCCESS";
    case Status::kNotImplemented:
        return "NOT_IMPLEMENTED";
    case Status::kInvalidParameter:
        return "INVALID_PARAMETER";
    case Status::kInvalidAddress:
        return "INVALID_ADDRESS";
    case Status::kWriteProtect:
        return "WRITE_PROTECT";
    case Status::kBadAlignment:
        return "BAD_ALIGNMENT";
    case Status::kAccessDenied:
        return "ACCESS_DENIED";
    case Status::kBusy:
        return "BUSY";
    case Status::kMsgTimeout:
        return "MSG_TIMEOUT";
    case Status::kInvalidHeader:
        return "INVALID_HEADER";
    case Status::kWrongConfig:
        return "WRONG_CONFIG";
    case Status::kError:
        return "ERROR";
    case Status::kResendNotSupported:
        return "RESEND_NOT_SUPPORTED";
    case Status::kDsiEndpointHalted:
        return "DSI_ENDPOINT_HALTED";
    case Status::kSiPayloadSizeNotAligned:
        return "SI_PAYLOAD_SIZE_NOT_ALIGNED";
    case Status::kSiRegistersInconsistent:
        return "SI_REGISTERS_INCONSISTENT";
    case Status::kDataDiscarded:
        return "DATA_DISCARDED";
    case Status::kDataOverrun:
        return "DATA_OVERRUN";
    }
    return "UNKNOWN";
}

std::string status_message(std::uint16_t status) {
    switch (static_cast<Status>(status)) {
    case Status::kSuccess:
        return "成功";
    case Status::kNotImplemented:
        return "设备未实现该命令";
    case Status::kInvalidParameter:
        return "请求参数非法";
    case Status::kInvalidAddress:
        return "地址无效或该寄存器未实现";
    case Status::kWriteProtect:
        return "寄存器写保护";
    case Status::kBadAlignment:
        return "访问地址未按 4 字节对齐";
    case Status::kAccessDenied:
        return "访问权限不足";
    case Status::kBusy:
        return "设备忙，稍后重试";
    case Status::kMsgTimeout:
        return "设备侧消息通道超时";
    case Status::kInvalidHeader:
        return "帧头非法";
    case Status::kWrongConfig:
        return "设备配置不匹配";
    case Status::kError:
        return "设备一般错误";
    case Status::kResendNotSupported:
        return "设备不支持重发";
    case Status::kDsiEndpointHalted:
        return "数据流端点已 halted";
    case Status::kSiPayloadSizeNotAligned:
        return "payload 长度未对齐";
    case Status::kSiRegistersInconsistent:
        return "SI 寄存器不一致";
    case Status::kDataDiscarded:
        return "数据被丢弃";
    case Status::kDataOverrun:
        return "数据溢出";
    }
    return "未知状态码 " + hex16(status);
}

StatusCategory categorize_status(std::uint16_t status) noexcept {
    switch (static_cast<Status>(status)) {
    case Status::kSuccess:
        return StatusCategory::kSuccess;
    case Status::kNotImplemented:
    case Status::kInvalidAddress:
    case Status::kResendNotSupported:
        return StatusCategory::kUnsupported;
    case Status::kWriteProtect:
    case Status::kAccessDenied:
        return StatusCategory::kPermission;
    default:
        return StatusCategory::kGeneralError;
    }
}

const char* status_category_name(StatusCategory category) noexcept {
    switch (category) {
    case StatusCategory::kSuccess:
        return "success";
    case StatusCategory::kUnsupported:
        return "unsupported";
    case StatusCategory::kPermission:
        return "permission";
    case StatusCategory::kGeneralError:
        return "general-error";
    }
    return "unknown";
}

ErrorCode error_code_for_status(std::uint16_t status) noexcept {
    switch (categorize_status(status)) {
    case StatusCategory::kSuccess:
        return ErrorCode::kOk;
    case StatusCategory::kUnsupported:
        return ErrorCode::kNotSupported;
    case StatusCategory::kPermission:
        return ErrorCode::kPermissionDenied;
    case StatusCategory::kGeneralError:
        break;
    }
    switch (static_cast<Status>(status)) {
    case Status::kInvalidParameter:
    case Status::kBadAlignment:
    case Status::kSiPayloadSizeNotAligned:
        return ErrorCode::kInvalidArgument;
    case Status::kBusy:
        return ErrorCode::kBusy;
    case Status::kMsgTimeout:
        return ErrorCode::kTimeout;
    default:
        return ErrorCode::kSdkError;
    }
}

Error make_status_error(std::uint16_t status, std::string_view context) {
    std::string message(context);
    message += "失败：设备返回状态 ";
    message += hex16(status);
    message += "（";
    message += status_message(status);
    message += "）";
    return make_error(error_code_for_status(status), std::move(message), status);
}

bool is_command_code(std::uint16_t command) noexcept {
    return command == static_cast<std::uint16_t>(Command::kReadMemoryCmd) ||
           command == static_cast<std::uint16_t>(Command::kWriteMemoryCmd) ||
           command == static_cast<std::uint16_t>(Command::kEventCmd);
}

bool is_acknowledge_code(std::uint16_t command) noexcept {
    return command == static_cast<std::uint16_t>(Command::kReadMemoryAck) ||
           command == static_cast<std::uint16_t>(Command::kWriteMemoryAck) ||
           command == static_cast<std::uint16_t>(Command::kPendingAck) ||
           command == static_cast<std::uint16_t>(Command::kEventAck);
}

std::uint16_t next_request_id(std::uint16_t id) noexcept {
    const auto next = static_cast<std::uint16_t>(id + 1);
    if (next == 0 || next == 0xffff) {
        return 1;
    }
    return next;
}

std::vector<std::uint32_t> plan_chunks(std::uint32_t total, std::uint32_t max_payload) {
    std::vector<std::uint32_t> chunks;
    if (total == 0) {
        return chunks;
    }
    // 小于 4 B 的上限无法同时满足「非末片 4 B 对齐」与「不超过上限」，按 4 B 起步；
    // 调用方（LibusbRegisterIo）另有 ≥ 1 的合法性校验。
    if (max_payload < 4) {
        max_payload = 4;
    }

    std::uint32_t wrapped = 0;
    std::uint32_t left = total;
    while (left > 0) {
        std::uint32_t chunk = left < max_payload ? left : max_payload;
        if (left > chunk) {
            chunk &= ~static_cast<std::uint32_t>(3);
            if (chunk == 0) {
                chunk = max_payload;
            }
        }
        if (chunk == 0) {
            return {};
        }
        chunks.push_back(chunk);
        wrapped += chunk;
        left = wrapped >= total ? 0 : total - wrapped;
    }
    return chunks;
}

WedgeDetector::WedgeDetector(unsigned consecutive_timeout_limit) noexcept
    : limit_(consecutive_timeout_limit == 0 ? 1 : consecutive_timeout_limit) {
}

void WedgeDetector::record_success() noexcept {
    consecutive_timeouts_ = 0;
}

void WedgeDetector::record_timeout() noexcept {
    if (consecutive_timeouts_ < limit_) {
        ++consecutive_timeouts_;
    }
}

unsigned WedgeDetector::consecutive_timeouts() const noexcept {
    return consecutive_timeouts_;
}

bool WedgeDetector::wedged() const noexcept {
    return consecutive_timeouts_ >= limit_;
}

std::string WedgeDetector::hint() const {
    if (!wedged()) {
        return {};
    }
    // 只陈述可观测事实：连续超时说明链路无响应，不推断设备固件或「读长度」这类根因。
    return "连续 " + std::to_string(consecutive_timeouts_) +
           " 次 U3VCP 事务超时，设备疑似 wedge；本层按帧头声明长度收满应答，不会截断帧。"
           "先尝试 libusb_reset_device / clear_halt / drain，仍无响应时断电重连或物理拔插 USB 线。";
}

std::string hex_dump(const std::uint8_t* data, std::size_t size, std::size_t max_bytes) {
    if (data == nullptr || size == 0) {
        return {};
    }
    const std::size_t count = size < max_bytes ? size : max_bytes;
    std::string out;
    out.reserve(count * 3 + 3);
    for (std::size_t i = 0; i < count; ++i) {
        if (i != 0) {
            out.push_back(' ');
        }
        std::array<char, 3> byte{};
        std::snprintf(byte.data(), byte.size(), "%02x", static_cast<unsigned>(data[i]));
        out.push_back(byte[0]);
        out.push_back(byte[1]);
    }
    if (size > count) {
        out += " ...";
    }
    return out;
}

} // namespace diesel::platform::driver::hikvision::u3v

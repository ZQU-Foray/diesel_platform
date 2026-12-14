#include "hikvision/u3v/stream.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace diesel::platform::driver::hikvision::u3v {
namespace {

std::string hex(std::uint64_t value) {
    std::array<char, 32> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "0x%llx", static_cast<unsigned long long>(value));
    return std::string(buffer.data());
}

std::uint16_t read_le_u16(const std::uint8_t* data) noexcept {
    return static_cast<std::uint16_t>(data[0]) |
           static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[1]) << 8);
}

std::uint32_t read_le_u32(const std::uint8_t* data) noexcept {
    return static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8) |
           (static_cast<std::uint32_t>(data[2]) << 16) |
           (static_cast<std::uint32_t>(data[3]) << 24);
}

std::uint64_t read_le_u64(const std::uint8_t* data) noexcept {
    return static_cast<std::uint64_t>(read_le_u32(data)) |
           (static_cast<std::uint64_t>(read_le_u32(data + 4)) << 32);
}

std::uint64_t align_up(std::uint64_t value, std::uint64_t alignment) noexcept {
    return alignment == 0 ? value : (value + alignment - 1) / alignment * alignment;
}

} // namespace

Result<SiParameters> compute_si_parameters(std::uint32_t info, std::uint64_t required_payload_size,
                                           std::uint32_t required_leader_size,
                                           std::uint32_t required_trailer_size,
                                           std::uint32_t maximum_transfer_size) {
    if (maximum_transfer_size == 0) {
        return make_error(ErrorCode::kInvalidArgument,
                          "SI 参数计算失败：主机单次 bulk IN 上限不能为 0");
    }
    const std::uint32_t shift = (info & kSirmInfoAlignmentMask) >> kSirmInfoAlignmentShift;
    // 对齐位是 log2(alignment)；2^20 以上对本机相机与 U3V 常见的 8/16 B 对齐毫无意义，
    // 视为设备上报异常，避免 1 << shift 溢出。
    if (shift > 20) {
        return make_error(ErrorCode::kInvalidArgument,
                          "SI 参数计算失败：SIRM Info 对齐位 log2=" + std::to_string(shift) +
                              " 超出合理范围（SIRM Info=" + hex(info) + "）");
    }
    const std::uint64_t alignment = static_cast<std::uint64_t>(1) << shift;
    const std::uint64_t aligned_transfer =
        static_cast<std::uint64_t>(maximum_transfer_size) / alignment * alignment;
    if (aligned_transfer == 0) {
        return make_error(ErrorCode::kInvalidArgument,
                          "SI 参数计算失败：主机单次上限 " + std::to_string(maximum_transfer_size) +
                              " B 小于 SI 对齐 " + std::to_string(alignment) + " B");
    }
    if (required_payload_size == 0) {
        return make_error(ErrorCode::kInvalidArgument,
                          "SI 参数计算失败：设备要求的载荷长度为 0（SIRM RequiredPayloadSize）");
    }

    SiParameters parameters;
    parameters.alignment = static_cast<std::uint32_t>(alignment);
    // 单块大小取「设备要求」与「主机上限」的较小值：设备按它切块，主机按它读块，
    // 任一方取大都会让另一方的单次传输被拆开或超时（真机实测设备只发 16 KiB）。
    parameters.payload_size = static_cast<std::uint32_t>(
        std::min<std::uint64_t>(required_payload_size, aligned_transfer));
    parameters.payload_count =
        static_cast<std::uint32_t>(required_payload_size / parameters.payload_size);
    if (parameters.payload_count == 0) {
        return make_error(ErrorCode::kInvalidArgument,
                          "SI 参数计算失败：载荷 " + std::to_string(required_payload_size) +
                              " B 不足以切成一块（单块 " + std::to_string(parameters.payload_size) +
                              " B）");
    }
    const std::uint64_t remainder = required_payload_size % parameters.payload_size;
    parameters.transfer1_size = static_cast<std::uint32_t>(align_up(remainder, alignment));
    parameters.transfer2_size = 0;

    // UVSP 的 leader/trailer 是同版本固件固定的结构（52 B / 32 B）。设备把 0 当作
    // 「未声明」，此时按 UVSP 固定长度写回；声明了别的长度说明固件版本不兼容，直接报错，
    // 而不是按错位的长度去解析。
    const std::uint64_t leader =
        required_leader_size == 0 ? kUvspLeaderSize : align_up(required_leader_size, alignment);
    const std::uint64_t trailer =
        required_trailer_size == 0 ? kUvspTrailerSize : align_up(required_trailer_size, alignment);
    if (leader != kUvspLeaderSize) {
        return make_error(ErrorCode::kNotSupported,
                          "SI 参数计算失败：设备要求的 UVSP leader " + std::to_string(leader) +
                              " B，本实现只支持 " + std::to_string(kUvspLeaderSize) + " B");
    }
    if (trailer != kUvspTrailerSize) {
        return make_error(ErrorCode::kNotSupported,
                          "SI 参数计算失败：设备要求的 UVSP trailer " + std::to_string(trailer) +
                              " B，本实现只支持 " + std::to_string(kUvspTrailerSize) + " B");
    }
    parameters.max_leader_size = static_cast<std::uint32_t>(leader);
    parameters.max_trailer_size = static_cast<std::uint32_t>(trailer);

    // 协商结果必须覆盖整帧载荷：块数、末块与对齐补齐任何一项算错都会让读侧少读/多读，
    // 表现为 trailer 长度不符而不是「看起来能跑」。
    const std::uint64_t covered = parameters.payload_bytes();
    if (covered < required_payload_size || covered - required_payload_size >= alignment) {
        return make_error(ErrorCode::kInternal,
                          "SI 参数计算失败：协商块 " + std::to_string(parameters.payload_size) +
                              " B × " + std::to_string(parameters.payload_count) + " + 末块 " +
                              std::to_string(parameters.transfer1_size) +
                              " B = " + std::to_string(covered) + " B，无法覆盖设备要求的 " +
                              std::to_string(required_payload_size) + " B");
    }
    return parameters;
}

Result<UvspLeader> parse_uvsp_leader(const std::uint8_t* data, std::size_t size) {
    if (data == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "解析 UVSP leader 失败：数据为空");
    }
    if (size != kUvspLeaderSize) {
        return make_error(ErrorCode::kInvalidArgument, "解析 UVSP leader 失败：长度 " +
                                                           std::to_string(size) + " B，期望 " +
                                                           std::to_string(kUvspLeaderSize) + " B");
    }
    const std::uint32_t magic = read_le_u32(data);
    if (magic != kUvspLeaderMagic) {
        return make_error(ErrorCode::kInternal, "解析 UVSP leader 失败：magic " + hex(magic) +
                                                    "，期望 " + hex(kUvspLeaderMagic) +
                                                    "（数据流失步：上一帧没有读干净或端点被复位）");
    }
    UvspLeader leader;
    leader.header_size = read_le_u16(data + 6);
    leader.frame_id = read_le_u64(data + 8);
    leader.payload_type = read_le_u16(data + 18);
    leader.timestamp = read_le_u64(data + 20);
    leader.pixel_format = read_le_u32(data + 28);
    leader.width = read_le_u32(data + 32);
    leader.height = read_le_u32(data + 36);
    leader.offset_x = read_le_u32(data + 40);
    leader.offset_y = read_le_u32(data + 44);
    if (leader.width == 0 || leader.height == 0) {
        return make_error(ErrorCode::kInternal, "解析 UVSP leader 失败：图像尺寸为 0（" +
                                                    std::to_string(leader.width) + "×" +
                                                    std::to_string(leader.height) + "）");
    }
    return leader;
}

Result<UvspTrailer> parse_uvsp_trailer(const std::uint8_t* data, std::size_t size) {
    if (data == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "解析 UVSP trailer 失败：数据为空");
    }
    if (size != kUvspTrailerSize) {
        return make_error(ErrorCode::kInvalidArgument, "解析 UVSP trailer 失败：长度 " +
                                                           std::to_string(size) + " B，期望 " +
                                                           std::to_string(kUvspTrailerSize) + " B");
    }
    const std::uint32_t magic = read_le_u32(data);
    if (magic != kUvspTrailerMagic) {
        return make_error(ErrorCode::kInternal, "解析 UVSP trailer 失败：magic " + hex(magic) +
                                                    "，期望 " + hex(kUvspTrailerMagic) +
                                                    "（数据流失步：载荷块数与协商值不符）");
    }
    UvspTrailer trailer;
    trailer.payload_size = read_le_u64(data + 20);
    return trailer;
}

UvspFrameReader::UvspFrameReader(StreamEndpoint& endpoint, const SiParameters& parameters)
    : endpoint_(endpoint), parameters_(parameters) {
}

Result<void> UvspFrameReader::receive_exact(std::uint8_t* buffer, std::size_t size,
                                            std::string_view what) {
    std::size_t received = 0;
    while (received < size) {
        const std::uint32_t budget = remaining_ms();
        if (budget == 0) {
            const std::string detail =
                "已收 " + std::to_string(received) + "/" + std::to_string(size) + " B";
            if (received == 0) {
                return make_error(ErrorCode::kTimeout,
                                  "等待 " + std::string(what) + " 超时（" + detail + "）");
            }
            return make_error(ErrorCode::kInternal, "收 " + std::string(what) + " 中途超时（" +
                                                        detail + "）：帧已被打断，端点需要清 halt");
        }
        auto chunk = endpoint_.receive_data(buffer + received, size - received, budget);
        if (!chunk.ok()) {
            if (chunk.error().code == ErrorCode::kTimeout && received == 0) {
                return chunk.error();
            }
            return make_error(chunk.error().code == ErrorCode::kTimeout ? ErrorCode::kInternal
                                                                        : chunk.error().code,
                              "收 " + std::string(what) + " 失败（已收 " +
                                  std::to_string(received) + "/" + std::to_string(size) + " B）：" +
                                  chunk.error().message,
                              chunk.error().vendor_code);
        }
        if (chunk.value() == 0) {
            return make_error(ErrorCode::kInternal,
                              "收 " + std::string(what) + " 时数据端点返回 0 B（端点被复位？）");
        }
        received += chunk.value();
    }
    return Result<void>::success();
}

Result<void> UvspFrameReader::drain_payload(std::uint64_t remaining) {
    std::vector<std::uint8_t> scratch(parameters_.payload_size);
    while (remaining > 0) {
        const std::size_t chunk =
            static_cast<std::size_t>(std::min<std::uint64_t>(remaining, scratch.size()));
        auto drained = receive_exact(scratch.data(), chunk, "丢弃的载荷");
        if (!drained.ok()) {
            return drained;
        }
        remaining -= chunk;
    }
    return Result<void>::success();
}

Result<UvspFrame> UvspFrameReader::read(std::uint8_t* buffer, std::size_t capacity,
                                        std::uint32_t timeout_ms) {
    if (buffer == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "读取 UVSP 帧失败：目标缓冲为空");
    }
    const std::uint64_t payload_bytes = parameters_.payload_bytes();
    if (payload_bytes == 0 || parameters_.payload_size == 0) {
        return make_error(ErrorCode::kInternal, "读取 UVSP 帧失败：SI 参数尚未协商");
    }
    deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

    auto leader_status = receive_exact(leader_bytes_.data(), leader_bytes_.size(), "UVSP leader");
    if (!leader_status.ok()) {
        if (leader_status.error().code == ErrorCode::kTimeout) {
            // 首字节都没到：端点里没有半帧，调用方可以安全重试（相机按 kTimeout 计「没出图」）。
            return leader_status.error();
        }
        (void)endpoint_.clear_data_halt();
        return leader_status.error();
    }
    auto leader = parse_uvsp_leader(leader_bytes_.data(), leader_bytes_.size());
    if (!leader.ok()) {
        (void)endpoint_.clear_data_halt();
        return leader.error();
    }

    const bool image = leader.value().payload_type == kUvspPayloadTypeImage;
    const bool fits = capacity >= payload_bytes;
    if (!image || !fits) {
        // 帧已经在总线上，必须读完再报错，否则残余字节会把下一帧读歪。
        auto drained = drain_payload(payload_bytes);
        if (!drained.ok()) {
            (void)endpoint_.clear_data_halt();
            return drained.error();
        }
        auto trailer = receive_exact(trailer_bytes_.data(), trailer_bytes_.size(), "UVSP trailer");
        if (!trailer.ok()) {
            (void)endpoint_.clear_data_halt();
            return trailer.error();
        }
        if (!image) {
            return make_error(
                ErrorCode::kInternal,
                "UVSP leader 的 payload type=" + std::to_string(leader.value().payload_type) +
                    "，本实现只支持图像帧（type=1）");
        }
        return make_error(ErrorCode::kFrameTooLarge,
                          "目标缓冲 " + std::to_string(capacity) + " B 装不下 " +
                              std::to_string(payload_bytes) + " B 的帧（已在设备侧丢弃本帧）");
    }

    auto payload_status =
        receive_exact(buffer, static_cast<std::size_t>(payload_bytes), "图像载荷");
    if (!payload_status.ok()) {
        (void)endpoint_.clear_data_halt();
        return payload_status.error();
    }
    auto trailer_status =
        receive_exact(trailer_bytes_.data(), trailer_bytes_.size(), "UVSP trailer");
    if (!trailer_status.ok()) {
        (void)endpoint_.clear_data_halt();
        return trailer_status.error();
    }
    auto trailer = parse_uvsp_trailer(trailer_bytes_.data(), trailer_bytes_.size());
    if (!trailer.ok()) {
        (void)endpoint_.clear_data_halt();
        return trailer.error();
    }
    if (trailer.value().payload_size != payload_bytes) {
        (void)endpoint_.clear_data_halt();
        return make_error(ErrorCode::kInternal,
                          "UVSP trailer 声明载荷 " + std::to_string(trailer.value().payload_size) +
                              " B，与 SI 协商的 " + std::to_string(payload_bytes) +
                              " B 不符（数据流失步）");
    }
    UvspFrame frame;
    frame.leader = leader.value();
    frame.payload_size = payload_bytes;
    return frame;
}

std::uint32_t UvspFrameReader::remaining_ms() const noexcept {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline_) {
        return 0;
    }
    const auto left =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline_ - now).count();
    // 向上取整到 ≥1 ms：避免剩余不足 1 ms 时把「还有预算」判成 0。
    return static_cast<std::uint32_t>(std::max<std::int64_t>(1, left));
}

UvspSession::UvspSession(RegisterIo& control, StreamEndpoint& endpoint)
    : control_(control), endpoint_(endpoint) {
}

UvspSession::~UvspSession() {
    if (streaming_) {
        (void)stop();
    }
}

Result<std::uint32_t> UvspSession::read_u32(std::uint64_t address, std::string_view what) {
    auto bytes = control_.read(address, 4);
    if (!bytes.ok()) {
        return make_error(bytes.error().code,
                          "读 " + std::string(what) + "（" + hex(address) + "）失败：" +
                              bytes.error().message,
                          bytes.error().vendor_code);
    }
    if (bytes.value().size() != 4) {
        return make_error(ErrorCode::kInternal,
                          "读 " + std::string(what) + "（" + hex(address) + "）只返回 " +
                              std::to_string(bytes.value().size()) + " B，期望 4 B");
    }
    return read_le_u32(bytes.value().data());
}

Result<std::uint64_t> UvspSession::read_u64(std::uint64_t address, std::string_view what) {
    auto bytes = control_.read(address, 8);
    if (!bytes.ok()) {
        return make_error(bytes.error().code,
                          "读 " + std::string(what) + "（" + hex(address) + "）失败：" +
                              bytes.error().message,
                          bytes.error().vendor_code);
    }
    if (bytes.value().size() != 8) {
        return make_error(ErrorCode::kInternal,
                          "读 " + std::string(what) + "（" + hex(address) + "）只返回 " +
                              std::to_string(bytes.value().size()) + " B，期望 8 B");
    }
    return read_le_u64(bytes.value().data());
}

Result<void> UvspSession::write_u32(std::uint64_t address, std::uint32_t value,
                                    std::string_view what) {
    std::array<std::uint8_t, 4> bytes{};
    bytes[0] = static_cast<std::uint8_t>(value & 0xff);
    bytes[1] = static_cast<std::uint8_t>((value >> 8) & 0xff);
    bytes[2] = static_cast<std::uint8_t>((value >> 16) & 0xff);
    bytes[3] = static_cast<std::uint8_t>((value >> 24) & 0xff);
    auto written = control_.write(address, bytes.data(), bytes.size());
    if (!written.ok()) {
        return make_error(written.error().code,
                          "写 " + std::string(what) + "（" + hex(address) + "=" +
                              std::to_string(value) + "）失败：" + written.error().message,
                          written.error().vendor_code);
    }
    return written;
}

void UvspSession::rollback() noexcept {
    streaming_ = false;
    // 回滚只做「别把设备留在采集开着」这一件事，任何错误都忽略：原始错误更有诊断价值。
    (void)write_u32(kAcquisitionStopRegister, 1, "AcquisitionStop");
    if (sirm_address_ != 0) {
        (void)write_u32(sirm_address_ + kSirmControlOffset, 0, "SIRM Control（关闭数据流）");
    }
    (void)endpoint_.clear_data_halt();
}

Result<void> UvspSession::start(std::uint64_t sbrm_address, std::uint32_t maximum_transfer_size) {
    if (streaming_) {
        return make_error(ErrorCode::kAlreadyOpen,
                          "USB3 Vision 取流已经在进行中，重复 start_grabbing 被拒绝");
    }
    sbrm_address_ = sbrm_address;
    if (sbrm_address_ == 0) {
        auto fallback = read_u64(kAbrmSbrmAddressOffset, "ABRM 里的 SBRM 地址");
        if (!fallback.ok()) {
            return fallback.error();
        }
        sbrm_address_ = fallback.value();
    }
    if (sbrm_address_ == 0) {
        return make_error(ErrorCode::kNotSupported,
                          "设备没有声明 SBRM，无法协商 SI 参数；USB3 Vision 取流必需 SBRM");
    }
    auto sirm = read_u64(sbrm_address_ + kSbrmSirmAddressOffset, "SBRM 里的 SIRM 地址");
    if (!sirm.ok()) {
        return sirm.error();
    }
    if (sirm.value() == 0) {
        return make_error(ErrorCode::kNotSupported, "设备 SBRM（" + hex(sbrm_address_) +
                                                        "）没有声明 SIRM 地址，无法协商 SI 参数");
    }
    sirm_address_ = sirm.value();

    auto info = read_u32(sirm_address_ + kSirmInfoOffset, "SIRM Info");
    if (!info.ok()) {
        return info.error();
    }
    auto payload =
        read_u64(sirm_address_ + kSirmRequiredPayloadSizeOffset, "SIRM RequiredPayloadSize");
    if (!payload.ok()) {
        return payload.error();
    }
    auto leader =
        read_u32(sirm_address_ + kSirmRequiredLeaderSizeOffset, "SIRM RequiredLeaderSize");
    if (!leader.ok()) {
        return leader.error();
    }
    auto trailer =
        read_u32(sirm_address_ + kSirmRequiredTrailerSizeOffset, "SIRM RequiredTrailerSize");
    if (!trailer.ok()) {
        return trailer.error();
    }
    auto parameters = compute_si_parameters(info.value(), payload.value(), leader.value(),
                                            trailer.value(), maximum_transfer_size);
    if (!parameters.ok()) {
        return parameters.error();
    }
    parameters_ = parameters.value();

    // 顺序是硬约束（真机 spike 验证）：先 Stop 再 Start，然后写 SI 参数，最后 control=1。
    // 在 Start 之前写 SI 参数或直接 control=1，设备会在第一次 bulk 读上超时。
    auto stop_status = write_u32(kAcquisitionStopRegister, 1, "AcquisitionStop");
    if (!stop_status.ok()) {
        rollback();
        return stop_status.error();
    }
    auto start_status = write_u32(kAcquisitionStartRegister, 1, "AcquisitionStart");
    if (!start_status.ok()) {
        rollback();
        return start_status.error();
    }
    const struct {
        std::uint64_t address;
        std::uint32_t value;
        const char* name;
    } fields[6] = {
        {sirm_address_ + kSirmMaxLeaderSizeOffset, parameters_.max_leader_size,
         "SIRM MaxLeaderSize"},
        {sirm_address_ + kSirmPayloadSizeOffset, parameters_.payload_size, "SIRM PayloadSize"},
        {sirm_address_ + kSirmPayloadCountOffset, parameters_.payload_count, "SIRM PayloadCount"},
        {sirm_address_ + kSirmTransfer1SizeOffset, parameters_.transfer1_size,
         "SIRM Transfer1Size"},
        {sirm_address_ + kSirmTransfer2SizeOffset, parameters_.transfer2_size,
         "SIRM Transfer2Size"},
        {sirm_address_ + kSirmMaxTrailerSizeOffset, parameters_.max_trailer_size,
         "SIRM MaxTrailerSize"},
    };
    for (const auto& field : fields) {
        auto written = write_u32(field.address, field.value, field.name);
        if (!written.ok()) {
            rollback();
            return written.error();
        }
    }
    // 这里**不能**再清数据端点的 halt：真机实测（.dsh-tmp/s4/grab4.cpp）在
    // AcquisitionStart 之后调用 libusb_clear_halt(0x83)，相机会停止出流，第一次
    // bulk IN 直接 LIBUSB_ERROR_TIMEOUT（spike 在 open 时清 halt 则 20/20 出帧）。
    // 端点 halt 由通道打开时统一清理（open_libusb_channel），起流路径不再碰它。
    auto control_status = write_u32(sirm_address_ + kSirmControlOffset, kSirmControlStreamEnable,
                                    "SIRM Control（打开数据流）");
    if (!control_status.ok()) {
        rollback();
        return control_status.error();
    }
    streaming_ = true;
    return Result<void>::success();
}

Result<void> UvspSession::stop() {
    if (!streaming_) {
        return Result<void>::success();
    }
    streaming_ = false;
    Error first = make_error(ErrorCode::kOk, "");
    bool failed = false;
    auto record = [&failed, &first](Result<void> result) {
        if (!result.ok() && !failed) {
            first = result.error();
            failed = true;
        }
    };
    if (sirm_address_ != 0) {
        record(write_u32(kAcquisitionStopRegister, 1, "AcquisitionStop"));
        record(write_u32(sirm_address_ + kSirmControlOffset, 0, "SIRM Control（关闭数据流）"));
    }
    record(endpoint_.clear_data_halt());
    if (failed) {
        return Result<void>::failure(first);
    }
    return Result<void>::success();
}

Result<UvspFrame> UvspSession::read_frame(std::uint8_t* buffer, std::size_t capacity,
                                          std::uint32_t timeout_ms) {
    if (!streaming_) {
        return make_error(ErrorCode::kNotOpen, "USB3 Vision 取流尚未 start_grabbing");
    }
    UvspFrameReader reader(endpoint_, parameters_);
    return reader.read(buffer, capacity, timeout_ms);
}

} // namespace diesel::platform::driver::hikvision::u3v

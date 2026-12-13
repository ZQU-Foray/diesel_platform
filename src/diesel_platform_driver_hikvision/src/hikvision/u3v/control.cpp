#include "hikvision/u3v/control.hpp"

#include <string>
#include <utility>

namespace diesel::platform::driver::hikvision::u3v {
namespace {

/// 把一次 ABRM 读取结果合并进设备信息。
void apply_abrm(U3vDeviceInfo& info, const AbrmFields& abrm) {
    info.model_name = abrm.model_name;
    info.serial_number = abrm.serial_number;
    info.response_time_ms = abrm.response_time_ms;
    info.manifest_address = abrm.manifest_address;
    info.sbrm_address = abrm.sbrm_address;
    info.abrm_readable = true;
}

} // namespace

U3vControl::U3vControl() = default;
U3vControl::~U3vControl() = default;

U3vControl::U3vControl(U3vControl&&) noexcept = default;
U3vControl& U3vControl::operator=(U3vControl&&) noexcept = default;

Result<std::vector<U3vDeviceInfo>> U3vControl::enumerate() {
    auto listed = enumerate_libusb_devices();
    if (!listed.ok()) {
        return listed.error();
    }
    std::vector<U3vDeviceInfo> devices = std::move(listed.value());
    for (U3vDeviceInfo& info : devices) {
        if (!info.open_error.empty()) {
            // USB 层就打不开（权限/占用）：保留条目，让现场看到 bus/address 原因。
            continue;
        }
        auto channel = open_libusb_channel(info.bus_number, info.device_address);
        if (!channel.ok()) {
            info.open_error = channel.error().message;
            info.open_error_code = channel.error().code;
            continue;
        }
        TransportOptions options;
        options.response_time_ms =
            info.response_time_ms == 0 ? kDefaultResponseTimeMs : info.response_time_ms;
        auto transport = LibusbRegisterIo::create(std::move(channel.value()), options);
        if (!transport.ok()) {
            info.open_error = transport.error().message;
            info.open_error_code = transport.error().code;
            continue;
        }
        auto abrm = u3v::read_abrm(*transport.value());
        if (!abrm.ok()) {
            info.open_error = abrm.error().message;
            info.open_error_code = abrm.error().code;
            continue;
        }
        apply_abrm(info, abrm.value());
    }
    return devices;
}

Result<void> U3vControl::attach(std::unique_ptr<BulkChannel> channel, U3vDeviceInfo info,
                                ChannelMode mode) {
    TransportOptions options;
    options.response_time_ms =
        info.response_time_ms == 0 ? kDefaultResponseTimeMs : info.response_time_ms;
    auto transport = LibusbRegisterIo::create(std::move(channel), options);
    if (!transport.ok()) {
        return transport.error();
    }

    auto abrm = u3v::read_abrm(*transport.value());
    if (!abrm.ok()) {
        Error error = abrm.error();
        error.message = "打开相机 " + info.describe() + " 成功，但读取 ABRM 失败：" + error.message;
        return error;
    }

    apply_abrm(info, abrm.value());
    transport_ = std::move(transport.value());
    device_ = std::move(info);
    mode_ = mode;
    return Result<void>::success();
}

Result<void> U3vControl::open(const U3vDeviceInfo& device, ChannelMode mode) {
    if (transport_) {
        return make_error(ErrorCode::kAlreadyOpen,
                          "相机已打开（" + device_.describe() + "），先 close() 再打开新设备");
    }
    auto channel = open_libusb_channel(device.bus_number, device.device_address, mode);
    if (!channel.ok()) {
        Error error = channel.error();
        error.message = "打开相机 bus " + std::to_string(device.bus_number) + " dev " +
                        std::to_string(device.device_address) + " 失败：" + error.message;
        return error;
    }
    return attach(std::move(channel.value()), device, mode);
}

Result<void> U3vControl::open_by_serial(std::string_view serial_number, ChannelMode mode) {
    if (serial_number.empty()) {
        return make_error(ErrorCode::kInvalidArgument, "按序列号打开失败：序列号为空");
    }
    auto devices = enumerate();
    if (!devices.ok()) {
        return devices.error();
    }

    const U3vDeviceInfo* match = nullptr;
    std::size_t matches = 0;
    for (const U3vDeviceInfo& info : devices.value()) {
        const bool serial_matches = info.serial_number == serial_number;
        const bool usb_serial_matches = info.usb_serial_number == serial_number;
        if (serial_matches || usb_serial_matches) {
            match = &info;
            ++matches;
        }
    }
    if (matches == 0) {
        return make_error(ErrorCode::kDeviceNotFound,
                          "找不到序列号为 " + std::string(serial_number) + " 的 U3V 相机");
    }
    if (matches > 1) {
        return make_error(ErrorCode::kDeviceAmbiguous, "序列号 " + std::string(serial_number) +
                                                           " 匹配到 " + std::to_string(matches) +
                                                           " 台相机");
    }
    if (!match->open_error.empty()) {
        // 保留枚举阶段的真实错误码：-3 权限、-6 BUSY、-4 设备已拔等不能一律当权限问题。
        const ErrorCode code = match->open_error_code == ErrorCode::kOk ? ErrorCode::kSdkError
                                                                        : match->open_error_code;
        return make_error(code, "相机 " + match->describe() + " 无法打开：" + match->open_error);
    }
    return open(*match, mode);
}

Result<void> U3vControl::open_by_address(std::uint8_t bus_number, std::uint8_t device_address,
                                         ChannelMode mode) {
    U3vDeviceInfo info;
    info.bus_number = bus_number;
    info.device_address = device_address;
    info.vendor_id = kVendorHikvision;
    info.product_id = kProductU3vCamera;
    return open(info, mode);
}

void U3vControl::close() {
    transport_.reset();
    device_ = U3vDeviceInfo{};
}

bool U3vControl::is_open() const noexcept {
    return transport_ != nullptr;
}

const U3vDeviceInfo& U3vControl::device() const noexcept {
    return device_;
}

RegisterIo& U3vControl::register_io() {
    return *transport_;
}

Result<std::vector<std::uint8_t>> U3vControl::read_register(std::uint64_t address,
                                                            std::size_t size) {
    if (!transport_) {
        return make_error(ErrorCode::kNotOpen,
                          "读取寄存器 " + std::to_string(address) + " 失败：相机未打开");
    }
    return transport_->read(address, size);
}

Result<void> U3vControl::write_register(std::uint64_t address, const std::uint8_t* data,
                                        std::size_t size) {
    if (!transport_) {
        return make_error(ErrorCode::kNotOpen,
                          "写寄存器 " + std::to_string(address) + " 失败：相机未打开");
    }
    return transport_->write(address, data, size);
}

Result<void> U3vControl::write_register(std::uint64_t address,
                                        const std::vector<std::uint8_t>& data) {
    return write_register(address, data.data(), data.size());
}

Result<AbrmFields> U3vControl::read_abrm() {
    if (!transport_) {
        return make_error(ErrorCode::kNotOpen, "读取 ABRM 失败：相机未打开");
    }
    auto abrm = u3v::read_abrm(*transport_);
    if (!abrm.ok()) {
        return abrm.error();
    }
    apply_abrm(device_, abrm.value());
    return abrm;
}

std::uint64_t U3vControl::manifest_address() const noexcept {
    return device_.manifest_address;
}

std::uint64_t U3vControl::sbrm_address() const noexcept {
    return device_.sbrm_address;
}

const TransportStats& U3vControl::stats() const noexcept {
    static const TransportStats kEmpty;
    return transport_ ? transport_->stats() : kEmpty;
}

ChannelMode U3vControl::channel_mode() const noexcept {
    return mode_;
}

StreamEndpoint* U3vControl::stream_endpoint() noexcept {
    return transport_ ? transport_->stream_endpoint() : nullptr;
}

bool U3vControl::stream_capable() noexcept {
    return stream_endpoint() != nullptr;
}

} // namespace diesel::platform::driver::hikvision::u3v

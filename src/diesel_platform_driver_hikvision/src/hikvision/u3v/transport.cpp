#include "hikvision/u3v/transport.hpp"

#include <libusb.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "hikvision/u3v/protocol.hpp"

namespace diesel::platform::driver::hikvision::u3v {
namespace {

std::string format_hex(std::uint64_t value, int width) {
    std::array<char, 32> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "0x%0*llx", width,
                  static_cast<unsigned long long>(value));
    return std::string(buffer.data());
}

std::string hex64(std::uint64_t value) {
    return format_hex(value, 16);
}

/// wedge 判定后的排障建议。
///
/// 只描述可观测事实与可执行动作，不再引用「单次 READ ≥ 2048 B 必然 wedge」这类被真机
/// 复核否定的因果断言（实测 2048/2060 B 读正常，≥4096 B 设备不回应但链路自行恢复）。
const char* wedge_diagnosis() noexcept {
    return "设备连续多次不回应；本层按帧头声明长度收满应答，不会截断帧。请先检查线缆/端口"
           "与设备供电，再尝试 libusb_reset_device、clear_halt 与 drain；若仍无响应，"
           "断电重连或物理拔插 USB 线。";
}

/// libusb 返回码 → 平台错误码；`opening` 区分「打开时找不到设备」与「传输中断开」。
ErrorCode map_libusb_error(int rc, bool opening) noexcept {
    switch (rc) {
    case LIBUSB_ERROR_NO_DEVICE:
        return opening ? ErrorCode::kDeviceNotFound : ErrorCode::kDisconnected;
    case LIBUSB_ERROR_NOT_FOUND:
        return ErrorCode::kDeviceNotFound;
    case LIBUSB_ERROR_ACCESS:
        return ErrorCode::kPermissionDenied;
    case LIBUSB_ERROR_BUSY:
        return ErrorCode::kBusy;
    case LIBUSB_ERROR_TIMEOUT:
        return ErrorCode::kTimeout;
    case LIBUSB_ERROR_OVERFLOW:
        return ErrorCode::kFrameTooLarge;
    case LIBUSB_ERROR_NO_MEM:
        return ErrorCode::kInternal;
    case LIBUSB_ERROR_PIPE:
        return ErrorCode::kInternal;
    default:
        return ErrorCode::kSdkError;
    }
}

Error libusb_failure(int rc, const std::string& action, bool opening = false) {
    std::string message =
        action + "失败：" + libusb_error_name(rc) + "（" + std::to_string(rc) + "）";
    if (rc == LIBUSB_ERROR_ACCESS) {
        message += "；检查 udev 规则（可选执行 scripts/install_usb3_permissions.sh）与设备占用";
    } else if (rc == LIBUSB_ERROR_BUSY) {
        message += "；设备被内核驱动或其它进程占用（不是权限问题）";
    } else if (rc == LIBUSB_ERROR_NO_DEVICE && opening) {
        message += "；设备可能已被拔出或 bus/address 变化，请重新枚举";
    }
    return make_error(map_libusb_error(rc, opening), std::move(message), rc);
}

/// 判断接口描述符是否为 U3V（IAD bFunctionClass=0xEF、bFunctionSubClass=0x05）。
bool is_u3v_interface(const libusb_interface_descriptor& descriptor) noexcept {
    return descriptor.bInterfaceClass == kU3vInterfaceClass &&
           descriptor.bInterfaceSubClass == kU3vInterfaceSubClass;
}

struct EndpointPair {
    std::uint8_t out = 0;
    std::uint8_t in = 0;
    bool valid() const noexcept {
        return out != 0 && in != 0;
    }
};

/// 在配置描述符里找 U3V 控制接口及它的两个 bulk 端点。
struct U3vInterface {
    std::uint8_t number = 0;
    EndpointPair endpoints;
    bool found = false;
};

/// @brief 清除控制接口两条 bulk 端点的 halt 状态；返回第一个非零 libusb 返回码。
///
/// claim 之后端点可能因上一次异常传输/切换 alt 残留 halt；这里显式清理一次再
/// 交给 `LibusbBulkChannel`。真机 probe5 证明 clear_halt 可立即恢复被
/// SET_INTERFACE 打挂的端点，且对正常端点返回 0。
int clear_endpoint_halt(libusb_device_handle* handle, const U3vInterface& control) {
    int first_error = 0;
    const std::uint8_t endpoints[2] = {control.endpoints.out, control.endpoints.in};
    for (const std::uint8_t endpoint : endpoints) {
        const int rc = libusb_clear_halt(handle, endpoint);
        if (rc != 0 && first_error == 0) {
            first_error = rc;
        }
    }
    return first_error;
}

U3vInterface find_u3v_control_interface(const libusb_config_descriptor& config) {
    U3vInterface fallback;
    for (int i = 0; i < config.bNumInterfaces; ++i) {
        const libusb_interface& interface = config.interface[i];
        for (int j = 0; j < interface.num_altsetting; ++j) {
            const libusb_interface_descriptor& descriptor = interface.altsetting[j];
            if (!is_u3v_interface(descriptor)) {
                continue;
            }
            EndpointPair pair;
            for (int k = 0; k < descriptor.bNumEndpoints; ++k) {
                const libusb_endpoint_descriptor& endpoint = descriptor.endpoint[k];
                if ((endpoint.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) !=
                    LIBUSB_TRANSFER_TYPE_BULK) {
                    continue;
                }
                if ((endpoint.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) == LIBUSB_ENDPOINT_IN) {
                    if (pair.in == 0) {
                        pair.in = endpoint.bEndpointAddress;
                    }
                } else if (pair.out == 0) {
                    pair.out = endpoint.bEndpointAddress;
                }
            }
            if (!pair.valid()) {
                continue;
            }
            U3vInterface candidate;
            candidate.number = descriptor.bInterfaceNumber;
            candidate.endpoints = pair;
            candidate.found = true;
            // 控制接口的 protocol 固定为 0；优先选它，否则退回第一个可用的 U3V 接口。
            if (descriptor.bInterfaceProtocol == 0) {
                return candidate;
            }
            if (!fallback.found) {
                fallback = candidate;
            }
        }
    }
    return fallback;
}

/// @brief 按 bInterfaceProtocol 找 U3V 数据/事件接口（各自只有一条 bulk IN 端点）。
struct StreamingInterface {
    std::uint8_t number = 0;
    std::uint8_t endpoint = 0;
    bool found = false;
};

StreamingInterface find_u3v_protocol_interface(const libusb_config_descriptor& config,
                                               std::uint8_t protocol) {
    for (int i = 0; i < config.bNumInterfaces; ++i) {
        const libusb_interface& interface = config.interface[i];
        for (int j = 0; j < interface.num_altsetting; ++j) {
            const libusb_interface_descriptor& descriptor = interface.altsetting[j];
            if (!is_u3v_interface(descriptor) || descriptor.bInterfaceProtocol != protocol) {
                continue;
            }
            for (int k = 0; k < descriptor.bNumEndpoints; ++k) {
                const libusb_endpoint_descriptor& endpoint = descriptor.endpoint[k];
                if ((endpoint.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) !=
                    LIBUSB_TRANSFER_TYPE_BULK) {
                    continue;
                }
                if ((endpoint.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) == LIBUSB_ENDPOINT_IN) {
                    StreamingInterface found;
                    found.number = descriptor.bInterfaceNumber;
                    found.endpoint = endpoint.bEndpointAddress;
                    found.found = true;
                    return found;
                }
            }
        }
    }
    return StreamingInterface{};
}

std::string read_string_descriptor(libusb_device_handle* handle, std::uint8_t index) {
    if (handle == nullptr || index == 0) {
        return {};
    }
    std::array<char, 256> buffer{};
    const int length = libusb_get_string_descriptor_ascii(
        handle, index, reinterpret_cast<unsigned char*>(buffer.data()),
        static_cast<int>(buffer.size()));
    if (length <= 0) {
        return {};
    }
    return std::string(buffer.data(), static_cast<std::size_t>(length));
}

/// @brief 数据端点的 libusb 实现：GVSP/SI 的 bulk IN 读取与 halt 清理。
///
/// 只持设备句柄的裸指针：句柄由 `LibusbBulkChannel` 关闭，本对象不拥有任何资源。
class LibusbStreamEndpoint final : public StreamEndpoint {
  public:
    LibusbStreamEndpoint(libusb_device_handle* handle, std::uint8_t endpoint) noexcept
        : handle_(handle), endpoint_(endpoint) {
    }

    std::uint8_t data_endpoint() const noexcept override {
        return endpoint_;
    }

    Result<std::size_t> receive_data(std::uint8_t* buffer, std::size_t capacity,
                                     std::uint32_t timeout_ms) override {
        if (handle_ == nullptr || buffer == nullptr || capacity == 0) {
            return make_error(ErrorCode::kInvalidArgument, "libusb 读数据端点失败：缓冲区为空");
        }
        int transferred = 0;
        const int rc = libusb_bulk_transfer(handle_, endpoint_, buffer, static_cast<int>(capacity),
                                            &transferred, static_cast<unsigned int>(timeout_ms));
        if (rc != 0) {
            return libusb_failure(rc, "bulk IN 读取 GVSP 数据");
        }
        return static_cast<std::size_t>(transferred);
    }

    Result<void> clear_data_halt() override {
        if (handle_ == nullptr) {
            return make_error(ErrorCode::kInvalidArgument, "清理数据端点 halt 失败：句柄已关闭");
        }
        const int rc = libusb_clear_halt(handle_, endpoint_);
        if (rc != 0) {
            return libusb_failure(rc, "清理数据端点 " + format_hex(endpoint_, 2) + " 的 halt");
        }
        return Result<void>::success();
    }

  private:
    libusb_device_handle* handle_ = nullptr;
    std::uint8_t endpoint_ = 0;
};

/// libusb 通道：拥有 context、设备句柄与已 claim 的接口（控制接口必有，取流时另有数据/事件接口）。
class LibusbBulkChannel final : public BulkChannel {
  public:
    LibusbBulkChannel(libusb_context* context, libusb_device_handle* handle,
                      std::vector<int> claimed_interfaces, std::uint8_t out_endpoint,
                      std::uint8_t in_endpoint, std::uint8_t data_endpoint)
        : context_(context), handle_(handle), interfaces_(std::move(claimed_interfaces)),
          out_endpoint_(out_endpoint), in_endpoint_(in_endpoint) {
        if (handle_ != nullptr && data_endpoint != 0) {
            stream_.reset(new LibusbStreamEndpoint(handle_, data_endpoint));
        }
    }

    ~LibusbBulkChannel() override {
        stream_.reset();
        if (handle_ != nullptr) {
            for (const int interface_number : interfaces_) {
                libusb_release_interface(handle_, interface_number);
            }
            libusb_close(handle_);
        }
        if (context_ != nullptr) {
            libusb_exit(context_);
        }
    }

    std::uint8_t out_endpoint() const noexcept override {
        return out_endpoint_;
    }

    std::uint8_t in_endpoint() const noexcept override {
        return in_endpoint_;
    }

    StreamEndpoint* stream_endpoint() noexcept override {
        return stream_.get();
    }

    Result<void> send(const std::uint8_t* data, std::size_t size,
                      std::uint32_t timeout_ms) override {
        if (data == nullptr || size == 0) {
            return make_error(ErrorCode::kInvalidArgument, "libusb 发送失败：空数据");
        }
        int transferred = 0;
        const int rc = libusb_bulk_transfer(
            handle_, out_endpoint_, const_cast<unsigned char*>(data), static_cast<int>(size),
            &transferred, static_cast<unsigned int>(timeout_ms));
        if (rc != 0) {
            return libusb_failure(rc, "bulk OUT 发送 U3VCP 请求");
        }
        if (transferred != static_cast<int>(size)) {
            return make_error(ErrorCode::kInternal,
                              "bulk OUT 短写：只发出 " + std::to_string(transferred) + " / " +
                                  std::to_string(size) + " B",
                              transferred);
        }
        return Result<void>::success();
    }

    Result<std::size_t> receive(std::uint8_t* buffer, std::size_t capacity,
                                std::uint32_t timeout_ms) override {
        if (buffer == nullptr || capacity == 0) {
            return make_error(ErrorCode::kInvalidArgument, "libusb 接收失败：缓冲区为空");
        }
        int transferred = 0;
        const int rc =
            libusb_bulk_transfer(handle_, in_endpoint_, buffer, static_cast<int>(capacity),
                                 &transferred, static_cast<unsigned int>(timeout_ms));
        if (rc != 0) {
            return libusb_failure(rc, "bulk IN 接收 U3VCP 应答");
        }
        return static_cast<std::size_t>(transferred);
    }

  private:
    libusb_context* context_ = nullptr;
    libusb_device_handle* handle_ = nullptr;
    std::vector<int> interfaces_;
    std::uint8_t out_endpoint_ = 0;
    std::uint8_t in_endpoint_ = 0;
    std::unique_ptr<LibusbStreamEndpoint> stream_;
};

} // namespace

std::uint32_t transaction_timeout_ms(std::uint32_t response_time_ms) noexcept {
    const std::uint64_t scaled =
        static_cast<std::uint64_t>(response_time_ms) * kResponseTimeMultiplier + kTimeoutMarginMs;
    if (scaled < kMinTransactionTimeoutMs) {
        return kMinTransactionTimeoutMs;
    }
    if (scaled > kMaxTransactionTimeoutMs) {
        return kMaxTransactionTimeoutMs;
    }
    return static_cast<std::uint32_t>(scaled);
}

LibusbRegisterIo::LibusbRegisterIo(std::unique_ptr<BulkChannel> channel, TransportOptions options)
    : channel_(std::move(channel)), options_(options), request_id_(options.first_request_id) {
    if (options_.max_attempts == 0) {
        options_.max_attempts = 1;
    }
    if (request_id_ == 0 || request_id_ == 0xffff) {
        request_id_ = kFirstRequestId;
    }
}

LibusbRegisterIo::~LibusbRegisterIo() = default;

StreamEndpoint* LibusbRegisterIo::stream_endpoint() noexcept {
    return channel_ ? channel_->stream_endpoint() : nullptr;
}

Result<std::unique_ptr<LibusbRegisterIo>>
LibusbRegisterIo::create(std::unique_ptr<BulkChannel> channel, TransportOptions options) {
    if (!channel) {
        return make_error(ErrorCode::kInvalidArgument, "创建 U3V 传输失败：BulkChannel 为空");
    }
    const std::uint8_t out = channel->out_endpoint();
    const std::uint8_t in = channel->in_endpoint();
    if ((out & LIBUSB_ENDPOINT_DIR_MASK) != 0) {
        return make_error(ErrorCode::kInvalidArgument, "创建 U3V 传输失败：OUT 端点 " +
                                                           format_hex(out, 2) +
                                                           " 带 IN 方向位（bit7），拒绝反向端点");
    }
    if ((in & LIBUSB_ENDPOINT_DIR_MASK) == 0) {
        return make_error(ErrorCode::kInvalidArgument, "创建 U3V 传输失败：IN 端点 " +
                                                           format_hex(in, 2) +
                                                           " 缺少 IN 方向位（bit7），拒绝反向端点");
    }
    if (out == in) {
        return make_error(ErrorCode::kInvalidArgument,
                          "创建 U3V 传输失败：收发端点相同（" + format_hex(out, 2) + "）");
    }
    if ((out & 0x0f) == 0 || (in & 0x0f) == 0) {
        return make_error(ErrorCode::kInvalidArgument,
                          "创建 U3V 传输失败：端点 0 是控制端点，不能承载 U3VCP bulk 事务");
    }

    auto transport =
        std::unique_ptr<LibusbRegisterIo>(new LibusbRegisterIo(std::move(channel), options));
    return transport;
}

Result<std::size_t> LibusbRegisterIo::receive_frame(std::vector<std::uint8_t>& buffer,
                                                    std::uint32_t timeout_ms,
                                                    std::size_t& progress) {
    progress = 0;
    if (buffer.size() < kHeaderSize) {
        return make_error(ErrorCode::kInvalidArgument,
                          "接收缓冲 " + std::to_string(buffer.size()) + " B 不足以容纳 " +
                              std::to_string(kHeaderSize) + " B 固定头");
    }

    // 关键事实（libusb 语义）：bulk IN 是「按主机申请长度分帧」的——设备一次回一帧，
    // 若主机申请长度小于设备要发的字节数，libusb 直接报 OVERFLOW/IO 并丢掉整次传输。
    // 因此**不能**先申请 12 B 收头再收 payload（真机实测会拿到 LIBUSB_ERROR_IO）。
    // 正确做法：第一次就用整个缓冲申请，设备的短包在帧尾结束本次传输；只有设备把
    // 一帧拆成多次传输时才需要后续补收。
    const std::size_t capacity = buffer.size();
    auto first = channel_->receive(buffer.data(), capacity, timeout_ms);
    if (!first.ok()) {
        return first.error();
    }
    if (first.value() == 0) {
        return make_error(ErrorCode::kInternal, "U3VCP 收帧返回 0 B");
    }
    std::size_t received = first.value();
    progress = received;

    if (received < kHeaderSize) {
        // 头还没收全（极少见：设备把 12 B 头单独发了一次短包）。
        return make_error(ErrorCode::kInternal, "U3VCP 帧头不完整：只收到 " +
                                                    std::to_string(received) + " / " +
                                                    std::to_string(kHeaderSize) + " B");
    }

    auto header_result = decode_header(buffer.data(), kHeaderSize);
    if (!header_result.ok()) {
        return header_result.error();
    }
    const Header header = header_result.value();
    const auto total = kHeaderSize + static_cast<std::size_t>(header.size);
    if (total > buffer.size()) {
        // 兜底：头里声明的 payload 超过接收缓冲。缓冲按 u16 上限开，正常永远进不来；
        // 真进来了说明缓冲常量被改坏，按超长帧丢弃而不是越界读。
        return make_error(ErrorCode::kFrameTooLarge,
                          "应答帧声明 payload " + std::to_string(header.size) +
                              " B，超过接收缓冲可容纳的 " +
                              std::to_string(buffer.size() - kHeaderSize) + " B；按超长帧丢弃");
    }

    // 设备把一帧拆成多次 bulk 传输时补齐；每次只申请「帧内还差多少」。
    unsigned transfers = 0;
    while (received < total) {
        if (++transfers > kMaxFrameTransfers) {
            progress = received;
            return make_error(ErrorCode::kInternal,
                              "应答帧分片过多（已收 " + std::to_string(received) + " / " +
                                  std::to_string(total) + " B，分片超过 " +
                                  std::to_string(kMaxFrameTransfers) + " 次）");
        }
        auto chunk = channel_->receive(buffer.data() + received, total - received, timeout_ms);
        if (!chunk.ok()) {
            progress = received;
            if (chunk.error().code == ErrorCode::kTimeout) {
                return make_error(ErrorCode::kInternal,
                                  "U3VCP 帧不完整：头声明 payload " + std::to_string(header.size) +
                                      " B，实收 " + std::to_string(received - kHeaderSize) +
                                      " B 后超时（id " + format_hex(header.id, 4) + "）");
            }
            return chunk.error();
        }
        if (chunk.value() == 0) {
            progress = received;
            return make_error(ErrorCode::kInternal, "U3VCP 帧不完整：payload 读取返回 0 B（已收 " +
                                                        std::to_string(received) + " / " +
                                                        std::to_string(total) + " B）");
        }
        received += chunk.value();
        progress = received;
    }

    return received;
}

Result<Frame> LibusbRegisterIo::transact(Command expected_ack, std::vector<std::uint8_t> request,
                                         std::uint16_t request_id, std::string_view context) {
    const std::uint32_t timeout_ms = transaction_timeout_ms(options_.response_time_ms);
    std::vector<std::uint8_t> buffer(kReceiveBufferSize);
    std::string last_error;
    ErrorCode last_code = ErrorCode::kTimeout;

    for (unsigned attempt = 1; attempt <= options_.max_attempts; ++attempt) {
        if (attempt > 1) {
            ++stats_.retries;
        }
        ++stats_.commands_sent;
        auto sent = channel_->send(request.data(), request.size(), timeout_ms);
        if (!sent.ok()) {
            const ErrorCode code = sent.error().code;
            if (code == ErrorCode::kPermissionDenied || code == ErrorCode::kDisconnected ||
                code == ErrorCode::kDeviceNotFound || code == ErrorCode::kNotOpen) {
                return sent.error();
            }
            last_error = sent.error().message;
            last_code = code;
            if (code == ErrorCode::kTimeout) {
                wedge_.record_timeout();
            }
            if (wedge_.wedged()) {
                break;
            }
            continue;
        }

        bool retry_attempt = false;
        for (unsigned pending = 0; pending < kMaxPendingPerAttempt && !retry_attempt; ++pending) {
            std::size_t progress = 0;
            auto received = receive_frame(buffer, timeout_ms, progress);
            if (progress > 0) {
                // 收到任意字节说明链路仍活着：清零连续超时计数。
                wedge_.record_success();
            }
            if (!received.ok()) {
                const ErrorCode code = received.error().code;
                if (code == ErrorCode::kFrameTooLarge || code == ErrorCode::kInternal) {
                    // 坏帧/超长帧：丢弃后继续收，不消耗命令重试次数。
                    ++stats_.discarded_acks;
                    last_code = code;
                    last_error = received.error().message;
                    continue;
                }
                if (code != ErrorCode::kTimeout) {
                    return received.error();
                }
                wedge_.record_timeout();
                last_code = ErrorCode::kTimeout;
                last_error = "等待 ACK 超时（" + std::to_string(timeout_ms) + " ms）";
                if (wedge_.wedged()) {
                    ++stats_.wedges;
                    std::string message(context);
                    message +=
                        "失败：连续超时 " + std::to_string(wedge_.consecutive_timeouts()) + " 次；";
                    message += wedge_diagnosis();
                    return make_error(ErrorCode::kTimeout, std::move(message));
                }
                retry_attempt = true;
                break;
            }

            // 整帧收全说明链路正常：清零连续超时计数。
            wedge_.record_success();

            auto frame_result = decode_frame(buffer.data(), received.value());
            if (!frame_result.ok()) {
                ++stats_.discarded_acks;
                last_code = ErrorCode::kInternal;
                last_error = frame_result.error().message;
                continue;
            }
            Frame frame = std::move(frame_result.value());

            if (frame.header.command == static_cast<std::uint16_t>(Command::kPendingAck)) {
                if (frame.header.id != request_id) {
                    // PENDING 也必须回显本次请求 id；对不上说明是上一条命令的残留。
                    ++stats_.discarded_acks;
                    continue;
                }
                ++stats_.pending_acks;
                // 设备承诺稍后回正式 ACK；继续等，不消耗重试次数。
                continue;
            }
            if (is_command_code(frame.header.command)) {
                return make_error(ErrorCode::kInternal,
                                  "端点方向错误：在 IN 端点 " +
                                      format_hex(channel_->in_endpoint(), 2) + " 收到请求帧 " +
                                      command_name(static_cast<Command>(frame.header.command)) +
                                      "（id " + format_hex(frame.header.id, 4) +
                                      "）；检查 bulk IN/OUT 端点是否接反");
            }
            if (frame.header.id != request_id) {
                // 上一个请求的迟到 ACK 或串话：丢弃后继续收，不计入命令重试。
                ++stats_.discarded_acks;
                continue;
            }
            if (frame.header.command != static_cast<std::uint16_t>(expected_ack)) {
                ++stats_.discarded_acks;
                last_code = ErrorCode::kInternal;
                last_error = "收到非期望应答 " + format_hex(frame.header.command, 4) + "（" +
                             command_name(static_cast<Command>(frame.header.command)) + "）";
                continue;
            }
            if (frame.header.field != static_cast<std::uint16_t>(Status::kSuccess)) {
                return make_status_error(frame.header.field, context);
            }
            return frame;
        }
    }

    std::string message(context);
    message += "失败：";
    message += last_error.empty() ? "未收到有效 ACK" : last_error;
    if (!wedge_.hint().empty()) {
        message += "；";
        message += wedge_.hint();
    }
    return make_error(last_code, std::move(message));
}

Result<std::vector<std::uint8_t>> LibusbRegisterIo::read_once(std::uint64_t address,
                                                              std::uint16_t size) {
    if (size == 0) {
        return std::vector<std::uint8_t>{};
    }
    // `size` 是 u16，天然不超过单帧 payload 上限（65535 B）：单次事务本身没有设备侧
    // 硬上限（旧的 2048 B 必 wedge 结论是主机缓冲过小的误诊）。生产大读仍请走
    // `read()`，它按 `kSingleReadLimit` 分片，单事务时延更可控。

    const std::uint16_t request_id = request_id_;
    request_id_ = next_request_id(request_id_);

    auto encoded = encode_read_command(address, size, request_id);
    if (!encoded.ok()) {
        return encoded.error();
    }
    const std::string context =
        "读取寄存器 " + hex64(address) + "（" + std::to_string(size) + " B）";
    auto frame = transact(Command::kReadMemoryAck, std::move(encoded.value()), request_id, context);
    if (!frame.ok()) {
        return frame.error();
    }
    const std::vector<std::uint8_t>& payload = frame.value().payload;
    if (payload.size() != size) {
        return make_error(ErrorCode::kInternal, context + "失败：READ_MEMORY_ACK payload 为 " +
                                                    std::to_string(payload.size()) + " B，与请求 " +
                                                    std::to_string(size) + " B 不符");
    }
    return payload;
}

Result<void> LibusbRegisterIo::write_once(std::uint64_t address, const std::uint8_t* data,
                                          std::size_t size) {
    if (size == 0) {
        return Result<void>::success();
    }
    if (data == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "写寄存器失败：数据指针为空");
    }
    if (size > static_cast<std::size_t>(kMaxPayloadSize) - kWriteCommandAddressSize) {
        return make_error(ErrorCode::kFrameTooLarge,
                          "单次 WRITE 长度 " + std::to_string(size) + " B 超过单帧上限 " +
                              std::to_string(kMaxPayloadSize - kWriteCommandAddressSize) + " B");
    }

    const std::uint16_t request_id = request_id_;
    request_id_ = next_request_id(request_id_);

    const auto size16 = static_cast<std::uint16_t>(size);
    auto encoded = encode_write_command(address, data, size, request_id);
    if (!encoded.ok()) {
        return encoded.error();
    }
    const std::string context = "写寄存器 " + hex64(address) + "（" + std::to_string(size) + " B）";
    auto frame =
        transact(Command::kWriteMemoryAck, std::move(encoded.value()), request_id, context);
    if (!frame.ok()) {
        return frame.error();
    }
    const std::vector<std::uint8_t>& payload = frame.value().payload;
    if (payload.size() < kWriteAckPayloadSize) {
        return make_error(ErrorCode::kInternal, context + "失败：WRITE_MEMORY_ACK payload 只有 " +
                                                    std::to_string(payload.size()) +
                                                    " B，期望至少 " +
                                                    std::to_string(kWriteAckPayloadSize) + " B");
    }
    const std::uint16_t written = load_u16_le(payload.data() + 2);
    if (written != size16) {
        return make_error(ErrorCode::kInternal, context + "失败：设备报告写入 " +
                                                    std::to_string(written) + " B，期望 " +
                                                    std::to_string(size16) + " B");
    }
    return Result<void>::success();
}

Result<std::vector<std::uint8_t>> LibusbRegisterIo::read(std::uint64_t address, std::size_t size) {
    if (size == 0) {
        return std::vector<std::uint8_t>{};
    }
    if (size > 0xffffffffull) {
        return make_error(ErrorCode::kInvalidArgument,
                          "读取长度 " + std::to_string(size) + " B 超出单次调用的可寻址范围");
    }

    const auto total = static_cast<std::uint32_t>(size);
    const std::vector<std::uint32_t> chunks = plan_chunks(total, kSingleReadLimit);
    std::vector<std::uint8_t> result;
    result.reserve(size);

    std::uint64_t offset = 0;
    for (std::size_t index = 0; index < chunks.size(); ++index) {
        const auto chunk = static_cast<std::uint16_t>(chunks[index]);
        auto part = read_once(address + offset, chunk);
        if (!part.ok()) {
            Error error = part.error();
            error.message = "读取寄存器 " + hex64(address) + " 共 " + std::to_string(size) +
                            " B 失败（第 " + std::to_string(index + 1) + "/" +
                            std::to_string(chunks.size()) + " 片，偏移 " + hex64(address + offset) +
                            "，长度 " + std::to_string(chunk) + " B）：" + error.message;
            return error;
        }
        result.insert(result.end(), part.value().begin(), part.value().end());
        offset += chunk;
    }
    return result;
}

Result<void> LibusbRegisterIo::write(std::uint64_t address, const std::uint8_t* data,
                                     std::size_t size) {
    if (size == 0) {
        return Result<void>::success();
    }
    if (data == nullptr) {
        return make_error(ErrorCode::kInvalidArgument, "写寄存器失败：数据指针为空");
    }

    const std::vector<std::uint32_t> chunks =
        plan_chunks(static_cast<std::uint32_t>(size), kSingleReadLimit);
    std::size_t offset = 0;
    for (std::size_t index = 0; index < chunks.size(); ++index) {
        const std::uint32_t chunk = chunks[index];
        auto part = write_once(address + offset, data + offset, chunk);
        if (!part.ok()) {
            Error error = part.error();
            error.message = "写寄存器 " + hex64(address) + " 共 " + std::to_string(size) +
                            " B 失败（第 " + std::to_string(index + 1) + "/" +
                            std::to_string(chunks.size()) + " 片，偏移 " + hex64(address + offset) +
                            "，长度 " + std::to_string(chunk) + " B）：" + error.message;
            return error;
        }
        offset += chunk;
    }
    return Result<void>::success();
}

const TransportStats& LibusbRegisterIo::stats() const noexcept {
    return stats_;
}

const TransportOptions& LibusbRegisterIo::options() const noexcept {
    return options_;
}

std::uint16_t LibusbRegisterIo::current_request_id() const noexcept {
    return request_id_;
}

std::string U3vDeviceInfo::describe() const {
    std::string text =
        "bus " + std::to_string(bus_number) + " dev " + std::to_string(device_address);
    const std::string& model = model_name.empty() ? product : model_name;
    if (!model.empty()) {
        text += " " + model;
    }
    const std::string& serial = serial_number.empty() ? usb_serial_number : serial_number;
    if (!serial.empty()) {
        text += " serial " + serial;
    }
    if (!open_error.empty()) {
        text += "（" + open_error + "）";
    }
    return text;
}

Result<std::vector<U3vDeviceInfo>> enumerate_libusb_devices() {
    libusb_context* context = nullptr;
    int rc = libusb_init(&context);
    if (rc < 0) {
        return libusb_failure(rc, "libusb_init", true);
    }

    libusb_device** devices = nullptr;
    const ssize_t count = libusb_get_device_list(context, &devices);
    if (count < 0) {
        libusb_exit(context);
        return libusb_failure(static_cast<int>(count), "libusb_get_device_list", true);
    }

    std::vector<U3vDeviceInfo> found;
    for (ssize_t index = 0; index < count; ++index) {
        libusb_device* device = devices[index];
        libusb_device_descriptor descriptor{};
        if (libusb_get_device_descriptor(device, &descriptor) != 0) {
            continue;
        }
        if (descriptor.idVendor != kVendorHikvision || descriptor.idProduct != kProductU3vCamera) {
            continue;
        }

        U3vDeviceInfo info;
        info.bus_number = libusb_get_bus_number(device);
        info.device_address = libusb_get_device_address(device);
        info.vendor_id = descriptor.idVendor;
        info.product_id = descriptor.idProduct;

        libusb_config_descriptor* config = nullptr;
        if (libusb_get_active_config_descriptor(device, &config) != 0 || config == nullptr) {
            // 没有活动配置时不可能是 U3V 相机，跳过。
            continue;
        }
        const U3vInterface control = find_u3v_control_interface(*config);
        if (!control.found) {
            libusb_free_config_descriptor(config);
            continue;
        }
        info.control_interface = control.number;
        info.out_endpoint = control.endpoints.out;
        info.in_endpoint = control.endpoints.in;
        libusb_free_config_descriptor(config);

        libusb_device_handle* handle = nullptr;
        rc = libusb_open(device, &handle);
        if (rc != 0 || handle == nullptr) {
            // 权限不足/被占用：仍返回条目，让上层给出可读错误而不是「找不到设备」。
            // 错误码必须一起保留：-3 才是权限（要补 udev 提示），-6 BUSY 不是。
            const Error failure = libusb_failure(rc, "打开 USB 设备", true);
            info.open_error = failure.message;
            info.open_error_code = failure.code;
            found.push_back(std::move(info));
            continue;
        }
        info.usb_serial_number = read_string_descriptor(handle, descriptor.iSerialNumber);
        info.manufacturer = read_string_descriptor(handle, descriptor.iManufacturer);
        info.product = read_string_descriptor(handle, descriptor.iProduct);
        libusb_close(handle);
        found.push_back(std::move(info));
    }

    libusb_free_device_list(devices, 1);
    libusb_exit(context);
    return found;
}

Result<std::unique_ptr<BulkChannel>> open_libusb_channel(std::uint8_t bus_number,
                                                         std::uint8_t device_address) {
    return open_libusb_channel(bus_number, device_address, ChannelMode::kControlOnly);
}

Result<std::unique_ptr<BulkChannel>>
open_libusb_channel(std::uint8_t bus_number, std::uint8_t device_address, ChannelMode mode) {
    libusb_context* context = nullptr;
    int rc = libusb_init(&context);
    if (rc < 0) {
        return libusb_failure(rc, "libusb_init", true);
    }

    libusb_device** devices = nullptr;
    const ssize_t count = libusb_get_device_list(context, &devices);
    if (count < 0) {
        libusb_exit(context);
        return libusb_failure(static_cast<int>(count), "libusb_get_device_list", true);
    }

    libusb_device* target = nullptr;
    for (ssize_t index = 0; index < count; ++index) {
        libusb_device* device = devices[index];
        if (libusb_get_bus_number(device) == bus_number &&
            libusb_get_device_address(device) == device_address) {
            target = device;
            break;
        }
    }
    if (target == nullptr) {
        libusb_free_device_list(devices, 1);
        libusb_exit(context);
        return make_error(ErrorCode::kDeviceNotFound, "找不到 USB 设备 bus " +
                                                          std::to_string(bus_number) + " dev " +
                                                          std::to_string(device_address) +
                                                          "；设备可能已拔出或地址变化，请重新枚举");
    }

    libusb_device_descriptor device_descriptor{};
    if (libusb_get_device_descriptor(target, &device_descriptor) != 0 ||
        device_descriptor.idVendor != kVendorHikvision ||
        device_descriptor.idProduct != kProductU3vCamera) {
        libusb_free_device_list(devices, 1);
        libusb_exit(context);
        return make_error(ErrorCode::kNotSupported, "USB 设备 bus " + std::to_string(bus_number) +
                                                        " dev " + std::to_string(device_address) +
                                                        " 不是 U3V 相机（期望 " +
                                                        format_hex(kVendorHikvision, 4) + ":" +
                                                        format_hex(kProductU3vCamera, 4) + "）");
    }

    libusb_device_handle* handle = nullptr;
    rc = libusb_open(target, &handle);
    if (rc != 0 || handle == nullptr) {
        libusb_free_device_list(devices, 1);
        libusb_exit(context);
        return libusb_failure(rc,
                              "打开 USB 设备 bus " + std::to_string(bus_number) + " dev " +
                                  std::to_string(device_address),
                              true);
    }

    // 配置描述符里一次找齐三类 U3V 接口：控制（protocol=0，bulk 对）、数据
    // （protocol=2，bulk IN）、事件（protocol=1，bulk IN）。取流模式必须拿到数据接口，
    // 事件接口只 claim 不读（S5 才接事件队列）。
    U3vInterface control;
    StreamingInterface data;
    StreamingInterface event;
    libusb_config_descriptor* config = nullptr;
    rc = libusb_get_active_config_descriptor(target, &config);
    if (rc != 0 || config == nullptr) {
        libusb_close(handle);
        libusb_free_device_list(devices, 1);
        libusb_exit(context);
        return libusb_failure(rc, "读取 USB 活动配置", true);
    }
    control = find_u3v_control_interface(*config);
    if (mode == ChannelMode::kStreaming) {
        data = find_u3v_protocol_interface(*config, kStreamingInterfaceProtocol);
        event = find_u3v_protocol_interface(*config, kEventInterfaceProtocol);
    }
    libusb_free_config_descriptor(config);
    libusb_free_device_list(devices, 1);

    if (!control.found) {
        libusb_close(handle);
        libusb_exit(context);
        return make_error(ErrorCode::kNotSupported,
                          "设备 bus " + std::to_string(bus_number) + " dev " +
                              std::to_string(device_address) +
                              " 没有 U3V 控制接口（bInterfaceClass=0xEF、"
                              "bInterfaceSubClass=0x05，含 bulk IN/OUT）");
    }
    if (mode == ChannelMode::kStreaming && !data.found) {
        libusb_close(handle);
        libusb_exit(context);
        return make_error(ErrorCode::kNotSupported,
                          "设备 bus " + std::to_string(bus_number) + " dev " +
                              std::to_string(device_address) +
                              " 没有声明 U3V 数据接口（bInterfaceProtocol=0x02 + bulk IN），"
                              "无法取流");
    }

    // 有内核驱动占用时尽量 detach；旧版 libusb 不实现该函数时忽略返回值。
    libusb_set_auto_detach_kernel_driver(handle, 1);
    std::vector<int> claimed;
    auto claim = [&](std::uint8_t interface_number) -> int {
        const int claim_rc = libusb_claim_interface(handle, static_cast<int>(interface_number));
        if (claim_rc == 0) {
            claimed.push_back(static_cast<int>(interface_number));
        }
        return claim_rc;
    };
    auto abandon = [&](const Error& error) -> Result<std::unique_ptr<BulkChannel>> {
        for (const int interface_number : claimed) {
            libusb_release_interface(handle, interface_number);
        }
        libusb_close(handle);
        libusb_exit(context);
        return Result<std::unique_ptr<BulkChannel>>::failure(error);
    };

    rc = claim(control.number);
    if (rc != 0) {
        return abandon(libusb_failure(rc, "claim 控制接口 " + std::to_string(control.number)));
    }
    if (mode == ChannelMode::kStreaming) {
        rc = claim(data.number);
        if (rc != 0) {
            return abandon(libusb_failure(rc, "claim 数据接口 " + std::to_string(data.number)));
        }
        // 事件接口是尽力而为：S4 不读事件队列，claim 失败不该拖垮取流。
        if (event.found) {
            (void)claim(event.number);
        }
    }

    // 真机证据（.dsh-tmp/hil-20261212/probe4.log、probe5.log）：claim 之后无条件
    // 调 libusb_set_interface_alt_setting(iface, 0) 虽然 rc=0，却会让该接口的两条
    // bulk 端点进入 halt，下一次 bulk OUT 必报 LIBUSB_ERROR_IO；clear_halt 立即恢复，
    // 再发 SET_INTERFACE 又失败。U3V 接口本来就工作在 alt 0，claim 不会改 alt
    // setting，因此这里不发 SET_INTERFACE（alt_setting_change_required() 只在目标
    // alt 与当前不同时才为真；本机 libusb 1.0.x 没有 get_interface_alt_setting，
    // 无法查询当前 alt，也说明我们没有任何需要切 alt 的路径）。
    //
    // 取流模式下 0x01/0x81/0x82/0x83 必须全部清 halt：真机 spike 显示只要漏掉数据
    // 端点，第一次 bulk IN 就停摆（LIBUSB_ERROR_PIPE / 超时）。
    int halt_error = clear_endpoint_halt(handle, control);
    if (halt_error == 0 && mode == ChannelMode::kStreaming) {
        for (const std::uint8_t endpoint : {data.endpoint, event.endpoint}) {
            if (endpoint == 0) {
                continue;
            }
            const int clear_rc = libusb_clear_halt(handle, endpoint);
            if (clear_rc != 0 && halt_error == 0) {
                halt_error = clear_rc;
            }
        }
    }
    if (halt_error != 0) {
        return abandon(libusb_failure(halt_error, "清理 bulk 端点的 halt 状态"));
    }

    std::unique_ptr<BulkChannel> channel(new LibusbBulkChannel(
        context, handle, std::move(claimed), control.endpoints.out, control.endpoints.in,
        mode == ChannelMode::kStreaming ? data.endpoint : std::uint8_t{0}));
    return channel;
}

} // namespace diesel::platform::driver::hikvision::u3v

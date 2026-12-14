#include "diesel/platform/link/robolink_host_link.hpp"

#include <exception>
#include <system_error>

namespace diesel::platform::link {
namespace {

// RoboLink v0.2 §5.1：500 ms 内无合法 **STATUS 类** 帧即断链（判活口径见 decision.md
// 「RoboLink 主机侧判活」）；HELLO 声明的默认心跳周期 20 ms。
constexpr std::uint64_t kLinkTimeoutMs = 500;
constexpr std::uint64_t kHeartbeatMs = 20;
// HELLO 未应答时的退避：初始 500 ms，每次重试 ×2，上限 5000 ms；
// 收到任意合法帧即回到初始值，并允许立刻重发（见 decision.md「RoboLink HELLO 重试退避」）。
// 数值来源：§5.1 判活周期 500 ms 的整数倍，保证退避不会与判活周期错拍；
// 实机联调可调，改动只动这两个常量。
constexpr std::uint64_t kHelloPendingInitialDelayMs = 500;
constexpr std::uint64_t kHelloPendingMaxDelayMs = 5000;
// 握手阶段的对端失联门限：kLinkTimeoutMs 的 2 倍。数值来源：§5.1 判活周期 500 ms 的
// 整数倍，且须容纳初始退避 500 ms 与一次翻倍后的 1000 ms 重发。
constexpr std::uint64_t kHelloPendingTimeoutMs = 2 * kLinkTimeoutMs;
// 收到合法帧时计入的重试次数：下一次重发前等待 kHelloPendingInitialDelayMs。
// 每次 step 最多 flush 的轮数：实时链路单步积压不会超过几帧，32 轮足以写空。
constexpr int kFlushRoundsPerStep = 32;
// 设备重开间隔是主机侧暂定值，电控联调时再验证。
constexpr std::uint64_t kOpenRetryMs = 200;
constexpr std::uint16_t kErrorUnsupported = 1;
constexpr std::uint16_t kErrorLengthMismatch = 2;
constexpr std::uint16_t kErrorDirectionViolation = 4;
// §4.2 HELLO_ACK.status：0 OK、1 版本不兼容、2 能力无交集。
constexpr std::uint8_t kHelloAckStatusOk = 0;
constexpr std::uint8_t kHelloAckStatusIncompatible = 1;
constexpr std::uint8_t kHelloAckStatusNoCapability = 2;
// §4.1 capabilities：bit n ⇔ Type n。
constexpr unsigned kMsgTypeHello = 0x01;
constexpr unsigned kMsgTypeHelloAck = 0x02;
constexpr unsigned kMsgTypeHeartbeat = 0x03;
constexpr unsigned kMsgTypeAck = 0x04;
constexpr unsigned kMsgTypeError = 0x05;
constexpr unsigned kMsgTypeStatus = 0x10;
constexpr unsigned kMsgTypeControl = 0x20;
constexpr unsigned kMsgTypeGimbalAttitude = 0x30;
// §4.6 safety_state：1 = 快照有效（PC 控制中）。
constexpr std::uint8_t kSafetyStateControlValid = 1;
// §1.2 帧头偏移。
constexpr std::size_t kFrameTimestampOffset = 8;
constexpr std::size_t kFrameTimestampSize = 4;

std::uint32_t frame_timestamp_us(const std::vector<std::uint8_t>& frame) {
    std::uint32_t value = 0;
    for (std::size_t index = 0; index < kFrameTimestampSize; ++index) {
        value |= static_cast<std::uint32_t>(frame[kFrameTimestampOffset + index]) << (8 * index);
    }
    return value;
}

// §4.1：PC 在 HELLO 中声明的能力集合，也是要求 MCU 声明的最小集合。
constexpr std::uint64_t kHostCapabilities =
    (std::uint64_t{1} << kMsgTypeHello) | (std::uint64_t{1} << kMsgTypeHelloAck) |
    (std::uint64_t{1} << kMsgTypeHeartbeat) | (std::uint64_t{1} << kMsgTypeAck) |
    (std::uint64_t{1} << kMsgTypeError) | (std::uint64_t{1} << kMsgTypeStatus) |
    (std::uint64_t{1} << kMsgTypeGimbalAttitude);

bool capability_declared(std::uint64_t capabilities, unsigned type) {
    return (capabilities & (std::uint64_t{1} << type)) != 0;
}

// 退避间隔：attempts 为将要进行的第几次退避重发（1 起），间隔 = 初始值 × 2^(attempts-1)，上限 5 s。
// hello_attempts_ 记录已完成的退避重发次数，下一次等待取 attempts+1。
std::uint64_t hello_retry_delay_ms(unsigned attempts) {
    std::uint64_t delay = kHelloPendingInitialDelayMs;
    for (unsigned index = 1; index < attempts && delay < kHelloPendingMaxDelayMs; ++index) {
        delay *= 2;
    }
    return delay < kHelloPendingMaxDelayMs ? delay : kHelloPendingMaxDelayMs;
}

} // namespace

RoboLinkHostLink::RoboLinkHostLink(UsbCdcPort& port) : port_(port), channel_(port) {
}

void RoboLinkHostLink::set_control_enabled(bool enabled) {
#ifndef NDEBUG
    control_enabled_ = enabled;
#else
    // 生产构建没有放行路径：安全闸永远是关的（见 decision.md）。
    (void)enabled;
    control_enabled_ = false;
#endif
}

void RoboLinkHostLink::disconnect(std::uint64_t now_ms) {
    port_.close();
    channel_.reset();
    state_ = HostLinkState::Disconnected;
    latest_status_.reset();
    latest_attitude_.reset();
    has_status_uptime_ = false;
    last_status_uptime_ms_ = 0;
    next_open_ms_ = now_ms + kOpenRetryMs;
}

void RoboLinkHostLink::queue_hello(std::uint64_t now_ms) {
    Hello hello;
    hello.proto_ver_major = 2; // RoboLink v0.2 §4.1
    hello.proto_ver_minor = 0; // RoboLink v0.2 §4.1
    hello.device_type = 1;     // 1 = PC（§4.1）
    hello.heartbeat_period_ms = static_cast<std::uint16_t>(kHeartbeatMs);
    // §4.1：capabilities 的 bit n ⇔ Type n，只声明本仓主机侧实际处理的消息：
    // 握手、心跳判活、回执报错、状态回读与云台姿态。
    hello.capabilities = kHostCapabilities;
    RoboLinkSlot slot;
    slot.type = 0x01;
    slot.flags = 0x04;
    slot.sequence = hello_seq_;
    slot.payload = encode_hello_payload(hello);
    if (channel_.queue_frame(encode_single_slot_frame(
            frame_seq_, static_cast<std::uint32_t>(now_ms * 1000), slot))) {
        ++frame_seq_;
        last_hello_ms_ = now_ms;
        last_tx_ms_ = now_ms;
    }
}

void RoboLinkHostLink::queue_hello_ack(std::uint16_t acked_sequence, std::uint8_t status,
                                       std::uint64_t now_ms) {
    HelloAck ack;
    ack.acked_msg_seq = acked_sequence;
    ack.negotiated_major = 2; // §4.2：协商出 min(双方 major)，v0.2 只有 2。
    ack.status = status;
    ack.heartbeat_period_ms = static_cast<std::uint16_t>(kHeartbeatMs);
    RoboLinkSlot slot;
    slot.type = 0x02;
    slot.flags = 0x0C;
    slot.sequence = 0;
    slot.payload = encode_hello_ack_payload(ack);
    if (channel_.queue_frame(encode_single_slot_frame(
            frame_seq_, static_cast<std::uint32_t>(now_ms * 1000), slot))) {
        ++frame_seq_;
        last_tx_ms_ = now_ms;
    }
}

void RoboLinkHostLink::queue_error(std::uint16_t error_code, std::uint64_t now_ms) {
    ErrorMessage error;
    error.error_code = error_code;
    RoboLinkSlot slot;
    slot.type = 0x05;
    slot.flags = 0x04;
    slot.sequence = 0;
    slot.payload = encode_error_payload(error);
    if (channel_.queue_frame(encode_single_slot_frame(
            frame_seq_, static_cast<std::uint32_t>(now_ms * 1000), slot))) {
        ++frame_seq_;
        last_tx_ms_ = now_ms;
    }
}

bool RoboLinkHostLink::queue_heartbeat(std::uint64_t now_ms) {
    if (!channel_.queue_frame(
            encode_frame(frame_seq_, static_cast<std::uint32_t>(now_ms * 1000), {})))
        return false;
    ++frame_seq_;
    last_tx_ms_ = now_ms;
    return true;
}

bool RoboLinkHostLink::send_queued(std::uint64_t now_ms) {
    // 单次 step 内把队列写完：若只 flush 一次，HELLO 的退避计时会因积压的
    // 心跳/回执被推迟，退避序列就与 kHelloPendingInitialDelayMs 的约定脱节。
    ssize_t written = 0;
    for (int round = 0; round < kFlushRoundsPerStep && channel_.has_pending_write(); ++round) {
        const ssize_t chunk = channel_.flush_once();
        if (chunk < 0) {
            disconnect(now_ms);
            return false;
        }
        written += chunk;
    }
    if (written < 0) {
        disconnect(now_ms);
        return false;
    }
    if (written > 0)
        last_tx_ms_ = now_ms;
    return true;
}

void RoboLinkHostLink::reenter_hello(std::uint64_t now_ms) {
    state_ = HostLinkState::HelloPending;
    latest_status_.reset();
    latest_attitude_.reset();
    has_status_uptime_ = false;
    last_status_uptime_ms_ = 0;
    queue_hello(now_ms);
}

HostLinkState RoboLinkHostLink::step(std::uint64_t now_ms) {
    if (state_ == HostLinkState::Disconnected) {
        // 打开在正序时间首次 step 之前总是允许；之后才受重开间隔约束。
        if (has_opened_ && now_ms < next_open_ms_)
            return state_;
        if (!port_.open()) {
            next_open_ms_ = now_ms + kOpenRetryMs;
            return state_;
        }
        channel_.reset();
        has_opened_ = true;
        state_ = HostLinkState::HelloPending;
        frame_seq_ = 0;
        hello_seq_ = 0;
        control_message_seq_ = 0;
        control_seq_ = 0;
        last_rx_ms_ = now_ms;
        last_tx_ms_ = now_ms;
        last_status_ms_ = now_ms;
        has_status_uptime_ = false;
        last_status_uptime_ms_ = 0;
        hello_attempts_ = 0;
        queue_hello(now_ms);
    }

    try {
        const auto frames = channel_.receive_once();
        for (const auto& frame : frames) {
            const auto slots = decode_frame(frame);
            if (!slots)
                continue;
            const std::uint64_t since_rx = now_ms - last_rx_ms_;
            last_rx_ms_ = now_ms;
            // 握手阶段收到任意合法帧即重置退避（m00094 Q2 裁定）。
            if (state_ == HostLinkState::HelloPending)
                hello_attempts_ = 0;
            (void)since_rx;
            for (const auto& slot : *slots) {
                switch (slot.type) {
                case 0x02: { // HELLO_ACK：只在 HelloPending 且对应本次 HELLO 时生效。
                    if (state_ != HostLinkState::HelloPending)
                        break;
                    const auto ack =
                        decode_hello_ack_payload(slot.payload.data(), slot.payload.size());
                    if (!ack || ack->acked_msg_seq != hello_seq_)
                        break;
                    if (ack->status != kHelloAckStatusOk) {
                        // §4.1/§4.2：版本不兼容或能力无交集时停留 HELLO，并保持 500 ms 起步
                        // 的退避重发；ACK 自身不携带协商结果，对端据重发的 HELLO 重新判定。
                        hello_attempts_ = 0;
                        break;
                    }
                    constexpr std::size_t kHelloAckHeartbeatOffset = 4; // §4.2 载荷偏移 4..5
                    peer_heartbeat_period_ms_ = static_cast<std::uint16_t>(
                        slot.payload[kHelloAckHeartbeatOffset] |
                        (slot.payload[kHelloAckHeartbeatOffset + 1] << 8));
                    state_ = HostLinkState::Ready;
                    frame_seq_ = 0; // §5.1：进入 READY 时重置帧序号。
                    control_message_seq_ = 0;
                    control_seq_ = 0;
                    last_status_ms_ = now_ms; // Ready 阶段的状态停发计时从这里起算。
                    hello_attempts_ =
                        1; // 收到对端确认即回到初始退避（decision.md「RoboLink 握手退避」）。
                    break;
                }
                case 0x01: { // MCU 的 HELLO：能力、版本、方向都要校验，并回 HELLO_ACK。
                    const auto hello =
                        decode_hello_payload(slot.payload.data(), slot.payload.size());
                    if (!hello) {
                        queue_error(kErrorLengthMismatch, now_ms);
                        break;
                    }
                    if (hello->device_type != 0) { // §4.1：MCU → PC 的 HELLO 必须来自下位机。
                        queue_error(kErrorDirectionViolation, now_ms);
                        break;
                    }
                    if (hello->proto_ver_major != 2) { // §4.1：大版本不一致走降级协商。
                        queue_hello_ack(slot.sequence, kHelloAckStatusIncompatible, now_ms);
                        break;
                    }
                    if ((hello->capabilities & kHostCapabilities) == 0) {
                        queue_hello_ack(slot.sequence, kHelloAckStatusNoCapability, now_ms);
                        break;
                    }
                    // §4.1：MCU 声明支持 GIMBAL_ATTITUDE 才发送 0x30；PC 必须先在
                    // HELLO 中向 MCU 声明该能力，因此这里同时校验双向。
                    if (!capability_declared(hello->capabilities, kMsgTypeGimbalAttitude)) {
                        latest_attitude_.reset();
                    }
                    queue_hello_ack(slot.sequence, kHelloAckStatusOk, now_ms);
                    break;
                }
                case 0x10: { // STATUS 类：系统状态回读，进入/维持 Active 的唯一来源。
                    const auto status =
                        decode_system_status_payload(slot.payload.data(), slot.payload.size());
                    if (!status)
                        break;
                    // §4.6：MCU 重启会让 uptime_ms 回退；PC 必须作废全部缓存并重新握手。
                    if (has_status_uptime_ && status->uptime_ms < last_status_uptime_ms_) {
                        reenter_hello(now_ms);
                        break;
                    }
                    has_status_uptime_ = true;
                    last_status_uptime_ms_ = status->uptime_ms;
                    latest_status_ = status;
                    last_status_ms_ = now_ms;
                    if (state_ == HostLinkState::HelloPending)
                        break;
                    // 进入 Active 须 safety_state == 1（快照有效 / PC 控制中）；
                    // 已在 Active 时允许 0x10、0x30 的合法状态帧维持，但只要状态回读
                    // 明确给出 safety_state != 1，立即退出 Active（不得凭旧状态继续下发控制）。
                    if (state_ == HostLinkState::Ready &&
                        status->safety_state == kSafetyStateControlValid) {
                        state_ = HostLinkState::Active;
                    } else if (state_ == HostLinkState::Active &&
                               status->safety_state != kSafetyStateControlValid) {
                        state_ = HostLinkState::Ready;
                    }
                    if (status_callback_) {
                        status_callback_(state_, false, latest_status_);
                    }
                    break;
                }
                case 0x30: { // GIMBAL_ATTITUDE：维持 Active，但不会把 Ready 推进到 Active。
                    const auto attitude =
                        decode_gimbal_attitude_payload(slot.payload.data(), slot.payload.size());
                    if (!attitude)
                        break;
                    latest_attitude_ =
                        ReceivedGimbalAttitude{*attitude, frame_timestamp_us(frame), now_ms};
                    if (status_callback_) {
                        status_callback_(state_, false, latest_status_);
                    }
                    break;
                }
                case 0x04:
                case 0x05:
                case 0x03:
                default:
                    // ACK / ERROR / HEARTBEAT 不维持 Active（判活口径见头文件与 decision.md）。
                    break;
                }
            }
        }
        if (now_ms < last_rx_ms_) {
            // 调用方时钟回退：契约是单调毫秒，无法判定活性，直接断链重建。
            // 断链后从「当前时间」重新起算重开间隔，避免卡在一个过去的时间点。
            disconnect(now_ms);
            next_open_ms_ = now_ms + kOpenRetryMs;
            return state_;
        }
        // 判活：只认 STATUS 类帧（0x10 / 0x30）。Ready/Active 超过 kLinkTimeoutMs
        // 收不到任何 STATUS 类帧就断链——ACK/ERROR/HEARTBEAT 都不刷这个计时（B5-3；
        // §5.1 判活周期 500 ms），也不再靠 last_rx_ 宽限「续命」。门限用 >=：500 ms
        // 整处即以 50 Hz 判活周期为粒度算作已错过一个周期。
        if ((state_ == HostLinkState::Ready || state_ == HostLinkState::Active) &&
            now_ms >= last_status_ms_ && now_ms - last_status_ms_ >= kLinkTimeoutMs) {
            disconnect(now_ms);
            return state_;
        }
        // 握手阶段没有 STATUS 判活可依，改用「自上次合法接收」判对端失联；门限取两倍
        // kLinkTimeoutMs，让 500 ms 起步的 HELLO 退避至少有两次重发机会（500/1000/2000…），
        // 否则首个间隔就贴着门限，退避序列无从生效。
        if (state_ == HostLinkState::HelloPending && now_ms >= last_rx_ms_ &&
            now_ms - last_rx_ms_ >= kHelloPendingTimeoutMs) {
            disconnect(now_ms);
            return state_;
        }
        if (state_ == HostLinkState::HelloPending && now_ms >= last_hello_ms_ &&
            now_ms - last_hello_ms_ >= hello_retry_delay_ms(hello_attempts_ + 1)) {
            // 首次重发用初始值，之后逐次翻倍；上限由 hello_retry_delay_ms 收敛到 5 s。
            // 计数代表「已重发次数 + 1」，入队前递增：等待值取 hello_attempts_ + 1，
            // 首发(0)→500 ms、1 次重发后→1000 ms、2 次→2000 ms……上限 5 s。
            ++hello_attempts_;
            queue_hello(now_ms);
        } else if (state_ != HostLinkState::HelloPending && now_ms >= last_tx_ms_ &&
                   now_ms - last_tx_ms_ >= kHeartbeatMs && !channel_.has_pending_write()) {
            queue_heartbeat(now_ms);
        }
        if (!send_queued(now_ms))
            return state_;
    } catch (const std::system_error&) {
        disconnect(now_ms);
    }
    return state_;
}

bool RoboLinkHostLink::queue_control(ControlSnapshot snapshot, std::uint64_t now_ms) {
    if (!control_enabled_) {
        last_control_error_ = "control gate disabled";
        return false;
    }
    if (state_ != HostLinkState::Active || !port_.is_open()) {
        last_control_error_ = "link not active";
        return false;
    }
    if (channel_.has_pending_write()) {
        last_control_error_ = "write pending";
        return false;
    }
    snapshot.control_seq = control_seq_;
    std::vector<std::uint8_t> frame;
    try {
        // encode 对 source / mode / flags / 非有限浮点等非法快照抛 std::invalid_argument；
        // 对外契约是 bool，统一收敛为 false 并记录原因（见 decision.md）。
        frame = make_control_snapshot_frame(frame_seq_, static_cast<std::uint32_t>(now_ms * 1000),
                                            control_message_seq_, snapshot);
    } catch (const std::exception& error) {
        last_control_error_ = error.what();
        return false;
    }
    if (!channel_.queue_frame(frame)) {
        last_control_error_ = "queue full";
        return false;
    }
    last_control_error_.clear();
    ++frame_seq_;
    ++control_message_seq_;
    ++control_seq_;
    return true;
}

} // namespace diesel::platform::link
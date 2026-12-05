#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "diesel/platform/link/robolink_byte_channel.hpp"
#include "diesel/platform/link/robolink_codec.hpp"

namespace diesel::platform::link {

enum class HostLinkState { Disconnected, HelloPending, Ready, Active };

// 接收时保留 MCU 采样/发帧时刻和 PC 本机接收时刻；两端时钟不能直接相减。
struct ReceivedGimbalAttitude {
    GimbalAttitude attitude;
    std::uint32_t frame_timestamp_us = 0;
    std::uint64_t received_at_ms = 0;
};

// 主机侧链路生命周期；时间由调用方提供，便于回放和无硬件测试。
// 不计算瞄准角，不自动产生控制指令，也不替代电控本地失联保护。
//
// 判活口径（RoboLink v0.2 §5.1，见 decision.md「2026-12-05 RoboLink v0.2 协议对齐（B5 批次）」第 3 条）：
// 只有 MCU → PC 的 STATUS 类帧（SYSTEM_STATUS 0x10 / GIMBAL_ATTITUDE 0x30，且帧层与
// 消息体均合法）才刷新 link liveness；ACK、ERROR、HELLO_ACK、HEARTBEAT 只表示
// 「本端发出的某条消息被处理」或「对端仍在跑」，不能证明 MCU 的状态回读仍在进行，
// 因此不维持链路活性。
//
// 控制安全闸（§7「控制权」）：默认关闭，关闭时 queue_control 恒返回 false，任何
// 生产路径都不下发 CONTROL_SNAPSHOT；仅调试构建可用 set_control_enabled(true)
// 在运行时放行（Release 下该函数被编译为空实现，无放行路径）。
class RoboLinkHostLink {
public:
    // 每次处理完一条合法 STATUS 类帧（0x10 / 0x30）后回调一次，供上层在状态跳变时
    // 做 UI 或日志。state 是该帧处理之后的链路状态；in_hello_pending 表示当前是否仍
    // 在握手阶段；status 是最新一次 SYSTEM_STATUS（0x30 触发的回调里可能为旧值）。
    // 回调允许为空。
    using StatusCallback = std::function<void(
        HostLinkState state, bool in_hello_pending, const std::optional<SystemStatus>& status)>;

    explicit RoboLinkHostLink(UsbCdcPort& port);

    // 控制安全闸。默认关；仅调试构建（NDEBUG 未定义）可打开，Release 构建调用无效。
    void set_control_enabled(bool enabled);
    bool control_enabled() const { return control_enabled_; }

    // 在每次 step() 内、判定断链之前调用；每个合法 STATUS 类帧最多触发一次。
    // 回调里可以调用 queue_control（例如收到 safety_state == 控制失联 时保留一帧
    // 零运动快照），但不得再次调用 step()。
    void set_status_callback(StatusCallback callback) { status_callback_ = std::move(callback); }

    // 执行一次非阻塞收发和超时检查；断线后按间隔重新尝试打开设备。
    HostLinkState step(std::uint64_t now_ms);

    // 只有收到有效握手和状态回读后才允许排入控制快照；序号由本链路统一分配。
    // 安全闸关闭、链路未 Active、写缓冲未排空、快照字段非法或链路已断开时返回 false，
    // 具体原因见 last_control_error()；本函数不抛异常。
    bool queue_control(ControlSnapshot snapshot, std::uint64_t now_ms);
    const std::string& last_control_error() const { return last_control_error_; }

    HostLinkState state() const { return state_; }
    const std::optional<SystemStatus>& latest_status() const { return latest_status_; }
    const std::optional<ReceivedGimbalAttitude>& latest_attitude() const { return latest_attitude_; }

private:
    void disconnect(std::uint64_t now_ms);
    void queue_hello(std::uint64_t now_ms);
    void queue_hello_ack(std::uint16_t acked_sequence, std::uint8_t status, std::uint64_t now_ms);
    void queue_error(std::uint16_t error_code, std::uint64_t now_ms);
    bool queue_heartbeat(std::uint64_t now_ms);
    void reenter_hello(std::uint64_t now_ms);
    bool send_queued(std::uint64_t now_ms);

    UsbCdcPort& port_;
    RoboLinkByteChannel channel_;
    HostLinkState state_ = HostLinkState::Disconnected;
    std::optional<SystemStatus> latest_status_;
    std::optional<ReceivedGimbalAttitude> latest_attitude_;
    std::uint64_t last_rx_ms_ = 0;
    std::uint64_t last_tx_ms_ = 0;
    std::uint64_t last_hello_ms_ = 0;
    std::uint64_t last_status_ms_ = 0;
    unsigned hello_attempts_ = 0;
    std::uint32_t last_status_uptime_ms_ = 0;
    bool has_status_uptime_ = false;

    StatusCallback status_callback_;
    std::string last_control_error_;
    bool control_enabled_ = false;
    // 是否已成功打开过设备：首次打开不受重开间隔约束（时间戳从 0 起的测试/联调）。
    bool has_opened_ = false;
    std::uint64_t next_open_ms_ = 0;
    std::uint16_t frame_seq_ = 0;
    std::uint16_t hello_seq_ = 0;
    // HELLO_ACK.heartbeat_period_ms 协商出的对端心跳周期；只记录，PC 心跳节拍不变。
    std::uint16_t peer_heartbeat_period_ms_ = 0;
    std::uint16_t control_message_seq_ = 0;
    std::uint32_t control_seq_ = 0;
};

}  // namespace diesel::platform::link

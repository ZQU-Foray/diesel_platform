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

/**
 * @brief 一帧姿态反馈及其两个时间戳。
 *
 * 保留 MCU 采样/发帧时刻和 PC 本机接收时刻；两端时钟不能直接相减。
 */
struct ReceivedGimbalAttitude {
    GimbalAttitude attitude;              ///< 解码后的姿态载荷。
    std::uint32_t frame_timestamp_us = 0; ///< MCU 写入帧头的时间戳（µs）。
    std::uint64_t received_at_ms = 0;     ///< PC 收到该帧时的 `now_ms`。
};

/**
 * @brief 主机侧链路生命周期；时间由调用方提供，便于回放和无硬件测试。
 *
 * 不计算瞄准角，不自动产生控制指令，也不替代电控本地失联保护。
 *
 * 状态迁移：HELLO_ACK 通过后进 Ready；**收到第一帧合法 SYSTEM_STATUS 即进 Active**
 * （§5.1「首次有效控制或状态帧收发」）。`SYSTEM_STATUS.safety_state` 与
 * `last_applied_control_seq` 是「PC 控制是否已经生效」的回读，**不参与**链路状态迁移：
 * 下位机在没接受过快照之前就报 safety_state=0，主机若等它等于 1 才进 Active 会互相等死。
 * 上层用这两个字段判断控制生效与否（停车、告警、回读核对），链路活性只看状态帧本身。
 *
 * 判活口径（RoboLink v0.2 §5.1；B5 批次决策见 decision.md「RoboLink v0.2 协议对齐」第 3 条）：
 * 只有 MCU → PC 的 STATUS 类帧（SYSTEM_STATUS 0x10 / GIMBAL_ATTITUDE 0x30，且帧层与
 * 消息体均合法）才刷新 link liveness；ACK、ERROR、HELLO_ACK、HEARTBEAT 只表示
 * 「本端发出的某条消息被处理」或「对端仍在跑」，不能证明 MCU 的状态回读仍在进行，
 * 因此不维持链路活性。
 *
 * 控制安全闸（§7「控制权」）：默认关闭，关闭时 queue_control 恒返回 false，任何
 * 生产路径都不下发 CONTROL_SNAPSHOT；由装配层显式调用 set_control_enabled(true)
 * 放行（Debug / Release 均可用，2027-01-01 起不再按构建类型编译掉）。
 */
class RoboLinkHostLink {
  public:
    /**
     * @brief 每次处理完一条合法 STATUS 类帧（0x10 / 0x30）后调一次，供上层做 UI 或日志。
     *
     * @param state             该帧处理之后的链路状态。
     * @param in_hello_pending  当前是否仍在握手阶段。
     * @param status            最新一次 SYSTEM_STATUS（0x30 触发的回调里可能是旧值）。
     *
     * 回调允许为空。
     */
    using StatusCallback = std::function<void(HostLinkState state, bool in_hello_pending,
                                              const std::optional<SystemStatus>& status)>;

    /**
     * @brief 绑定端口；**不**接管其所有权，也不在构造时打开设备。
     * @param port 收发所用的 USB CDC 端口，生命周期必须长于本对象。
     */
    explicit RoboLinkHostLink(UsbCdcPort& port);

    /**
     * @brief 控制安全闸。默认关；Debug / Release 都可打开。
     * @param enabled true 放行 queue_control，false 关闭。
     */
    void set_control_enabled(bool enabled);

    /// @return 控制安全闸当前是否打开。
    bool control_enabled() const {
        return control_enabled_;
    }

    /**
     * @brief 注册状态回调。
     *
     * 在每次 `step()` 内、判定断链之前调用；每个合法 STATUS 类帧最多触发一次。
     * 回调里可以调用 `queue_control`（例如收到 `safety_state == 控制失联` 时保留一帧
     * 零运动快照），但**不得**再次调用 `step()`。
     *
     * @param callback 回调；传空可注销。
     */
    void set_status_callback(StatusCallback callback) {
        status_callback_ = std::move(callback);
    }

    /**
     * @brief 执行一次非阻塞收发和超时检查。
     *
     * 断线后按间隔重新尝试打开设备；`now_ms` 由调用方提供（测试可注入假时钟，从 0 起）。
     *
     * @param now_ms 调用方单调时钟（毫秒）。
     * @return 本次调用处理完之后的链路状态。
     */
    HostLinkState step(std::uint64_t now_ms);

    /**
     * @brief 排入一帧控制快照。
     *
     * 只有收到有效握手和状态回读后才允许排入；序号由本链路统一分配。
     *
     * @param snapshot 控制快照（按值传入，排队后由本对象持有）。
     * @param now_ms   调用方单调时钟（毫秒）。
     * @return 安全闸关闭、链路未 Active、写缓冲未排空、快照字段非法或链路已断开时
     *         返回 false，具体原因见 `last_control_error()`；本函数不抛异常。
     */
    bool queue_control(ControlSnapshot snapshot, std::uint64_t now_ms);

    /// @return 最近一次 `queue_control` 失败的原因；成功后清空。
    const std::string& last_control_error() const {
        return last_control_error_;
    }

    /// @return 当前链路状态。
    HostLinkState state() const {
        return state_;
    }

    /// @return 最近一次合法 SYSTEM_STATUS；从未收到时为空。
    const std::optional<SystemStatus>& latest_status() const {
        return latest_status_;
    }

    /// @return 最近一次合法 GIMBAL_ATTITUDE；从未收到时为空。
    const std::optional<ReceivedGimbalAttitude>& latest_attitude() const {
        return latest_attitude_;
    }

  private:
    void disconnect(std::uint64_t now_ms);
    void queue_hello(std::uint64_t now_ms);
    void queue_hello_ack(std::uint16_t acked_sequence, std::uint8_t status, std::uint64_t now_ms);
    void queue_error(std::uint16_t error_code, std::uint64_t now_ms);
    bool queue_heartbeat(std::uint64_t now_ms);
    void reenter_hello(std::uint64_t now_ms);
    bool send_queued(std::uint64_t now_ms);

    UsbCdcPort& port_;                                      ///< 外部持有的端口，不拥有。
    RoboLinkByteChannel channel_;                           ///< 字节 ↔ 帧桥接。
    HostLinkState state_ = HostLinkState::Disconnected;     ///< 当前链路状态。
    std::optional<SystemStatus> latest_status_;             ///< 最近一次 SYSTEM_STATUS。
    std::optional<ReceivedGimbalAttitude> latest_attitude_; ///< 最近一次姿态。
    std::uint64_t last_rx_ms_ = 0;                          ///< 最近一次有效 STATUS 帧的接收时刻。
    std::uint64_t last_tx_ms_ = 0;                          ///< 最近一次成功发送的时刻。
    std::uint64_t last_hello_ms_ = 0;                       ///< 最近一次 HELLO 的发送时刻。
    std::uint64_t last_status_ms_ = 0;        ///< 最近一次合法 SYSTEM_STATUS 的接收时刻。
    unsigned hello_attempts_ = 0;             ///< 当前 HelloPending 阶段已发 HELLO 次数。
    std::uint32_t last_status_uptime_ms_ = 0; ///< 上一帧 SYSTEM_STATUS 的 uptime，用于识别重启。
    bool has_status_uptime_ = false;          ///< 是否已收到过 SYSTEM_STATUS。

    StatusCallback status_callback_; ///< 状态回调，可为空。
    std::string last_control_error_; ///< 最近一次 queue_control 失败原因。
    bool control_enabled_ = false;   ///< 控制安全闸（调试构建才可打开）。
    /// 是否已成功打开过设备：首次打开不受重开间隔约束（时间戳从 0 起的测试/联调）。
    bool has_opened_ = false;
    std::uint64_t next_open_ms_ = 0; ///< 下次允许尝试重开设备的时刻。
    std::uint16_t frame_seq_ = 0;    ///< 下一帧帧序号。
    std::uint16_t hello_seq_ = 0;    ///< 下一条 HELLO 消息序号。
    /// HELLO_ACK.heartbeat_period_ms 协商出的对端心跳周期；只记录，PC 心跳节拍不变。
    std::uint16_t peer_heartbeat_period_ms_ = 0;
    std::uint16_t control_message_seq_ = 0; ///< 下一条 CONTROL_SNAPSHOT 消息序号。
    std::uint32_t control_seq_ = 0;         ///< 下一条控制指令序号。
};

} // namespace diesel::platform::link

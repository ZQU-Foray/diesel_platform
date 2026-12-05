#pragma once

#include <cstddef>
#include <cstdint>
#include <array>
#include <optional>
#include <vector>

namespace diesel::platform::link {

// 候选槽位一条消息的编号、序号与原始载荷
struct RoboLinkSlot {
    std::uint8_t type = 0;
    std::uint8_t flags = 0;
    std::uint16_t sequence = 0;
    std::vector<std::uint8_t> payload;
};

// 视觉联调所需的控制快照  字段顺序和长度来自 组织候选协议
// 云台目标角按 rad，角速度按 rad/s。
struct ControlSnapshot {
    std::uint32_t control_seq = 0;   // 指令编号
    std::uint8_t source = 2;        // 命令来源
    std::uint8_t mode = 2;          // 使用模式 (期望使用模式)
    std::uint16_t flags = 0;        // 哪些控制部分有效
    float chassis_vx = 0;
    float chassis_vy = 0;
    float chassis_wz = 0;
    // v0.2 §4.7：世界系目标角（rad），不是云台系相对角，也不是当前反馈角。
    float gimbal_yaw_rad = 0;
    float gimbal_pitch_rad = 0;

    float gimbal_yaw_rate = 0;
    float gimbal_pitch_rate = 0;
    float friction_rads = 0;
    float feeder_rads = 0;
    std::uint16_t validity_hint_ms = 0;
};

// 解码后的控制快照：载荷里的全部字段按位保留，flags 为 0 的子系统字段
// 只是「垃圾值」，调用方必须按 flags 判断是否使用，不得直接读取。
struct DecodedControlSnapshot {
    ControlSnapshot snapshot;
    // 载荷原始字节（≥ 48 B）。PC 不解释 offset 48 之后的扩展字段，
    // 只做字节透传；见 decision.md「CONTROL 扩展载荷」条目。
    std::vector<std::uint8_t> raw;
};


struct SystemDiagnostics {
    std::uint32_t rx_frames = 0;
    std::uint32_t tx_frames = 0;
    std::uint32_t crc_errors = 0;
    std::uint16_t rx_overflow = 0;
    std::uint16_t tx_busy_drop = 0;
    std::uint16_t queue_drop = 0;
    std::uint8_t event_queue_depth = 0;
};

// 电控回传状态 核心 28 B，诊断尾部可选 24 B
struct SystemStatus {
    std::uint32_t uptime_ms = 0;
    std::uint8_t mode = 0;
    std::uint8_t control_source = 0;
    std::uint8_t safety_state = 0;
    std::uint32_t last_rx_control_seq = 0;
    std::uint32_t last_accepted_control_seq = 0;
    std::uint32_t last_applied_control_seq = 0;
    std::uint16_t control_msg_age_ms = 0;
    std::uint8_t link_state = 0;
    std::uint32_t fault_flags = 0;
    std::optional<SystemDiagnostics> diagnostics;
};

// RoboLink v0.2 §4.8：云台系到世界系的姿态反馈，四元数按 w,x,y,z 排列。
struct GimbalAttitude {
    std::uint32_t sample_time_us = 0;
    std::array<float, 4> quaternion_wxyz{};
    std::array<float, 3> gyro_rad_s{};
    std::uint8_t imu_state = 0;
    bool attitude_valid = false;
};

// 双端建链消息    字段布局来自候选协议
struct Hello {
    std::uint8_t proto_ver_major = 2;
    std::uint8_t proto_ver_minor = 0;
    std::uint8_t device_type = 1;
    std::array<std::uint8_t, 3> fw_version{};
    std::uint32_t git_short = 0;
    std::uint64_t capabilities = 0;
    /// @brief 声明本端心跳周期（ms）；§4.1 要求 > 0（0 按默认 50 处理）。20 与
    /// `RoboLinkHostLink::kHeartbeatMs` 同一口径（§5.1 心跳默认 20 ms）。
    std::uint16_t heartbeat_period_ms = 20;
    /// @brief 声明本端可接收的最大帧；§4.1 取值域 [96, 512]，512 为帧层整帧上限（§1.1）。
    std::uint16_t max_frame_bytes = 512;
    std::uint32_t device_id_digest = 0;
};

struct HelloAck {
    std::uint16_t acked_msg_seq = 0;
    std::uint8_t negotiated_major = 2;
    std::uint8_t status = 0;
    /// @brief 本端心跳周期（ms）；§4.2 语义同 HELLO（§4.1，0 按默认 50 处理）。
    std::uint16_t heartbeat_period_ms = 20;
};

struct Ack {
    std::uint8_t acked_msg_type = 0;
    std::uint16_t acked_msg_seq = 0;
    std::uint8_t ack_state = 0;
    std::uint16_t error_code = 0;
};

struct ErrorMessage {
    std::uint16_t error_code = 0;
    std::vector<std::uint8_t> detail;
};



// 编解码完整帧 可包含多个槽位 空槽位集合表示零槽保活帧。
// 载荷长度按 RoboLink v0.2 §7.1「≥ 注册表最小长度」校验，超长尾部忽略；
// 编码前执行与 decode_frame 同一套消息体校验（保留位、枚举白名单、bit=1 子系统浮点
// 有限性），非法输入抛 std::invalid_argument——本机会发的帧对端必然接受。
std::vector<std::uint8_t> encode_frame(
    std::uint16_t frame_seq, std::uint32_t timestamp_us,
    const std::vector<RoboLinkSlot>& slots);
// 帧层 + 槽位层 + 消息体层（保留位、枚举白名单、bit=1 子系统浮点有限性）全量校验。
std::optional<std::vector<RoboLinkSlot>> decode_frame(
    const std::vector<std::uint8_t>& frame);

// 单槽位便捷入口；参数非法时抛异常
std::vector<std::uint8_t> encode_single_slot_frame(
    std::uint16_t frame_seq, std::uint32_t timestamp_us,
    const RoboLinkSlot& slot);

// 输入应为帧解析器给出的完整帧；本函数仍独立复核长度与 CRC
std::optional<RoboLinkSlot> decode_single_slot_frame(
    const std::vector<std::uint8_t>& frame);

// 只负责 48 B 核心载荷，不直接打开 USB，也不读取自瞄模块的 C++ 结构体。
std::vector<std::uint8_t> encode_control_snapshot_payload(
    const ControlSnapshot& snapshot);

// 解码控制快照载荷：接受 ≥ 48 B（§7.1 超长字段忽略，扩展字节原样放进 raw）。
// 拒绝：offset 46 保留位非 0、flags 已知位之外非 0、bit=1 子系统浮点非有限。
std::optional<DecodedControlSnapshot> decode_control_snapshot_payload(
    const std::uint8_t* data, std::size_t size);

// 接受 ≥ 28 B 的核心载荷；≥ 52 B 时再读 24 B 诊断尾部。
// 未知枚举按 v0.2 §4.6 映射（mode→SAFETY、source→NONE、safety→2），不拒收；
// offset 7 保留字节非 0 拒收；诊断尾部 offset 47 与 48..51 保留字节忽略。
std::optional<SystemStatus> decode_system_status_payload(
    const std::uint8_t* data, std::size_t size);
// 只解码 36 B 载荷；attitude_valid 为 false 时不得使用四元数与角速度。
std::optional<GimbalAttitude> decode_gimbal_attitude_payload(
    const std::uint8_t* data, std::size_t size);

// 握手、确认、错误与心跳载荷只处理字段，不处理发送周期和重连状态机。
std::vector<std::uint8_t> encode_hello_payload(const Hello& message);
std::optional<Hello> decode_hello_payload(const std::uint8_t* data, std::size_t size);
std::vector<std::uint8_t> encode_hello_ack_payload(const HelloAck& message);
std::optional<HelloAck> decode_hello_ack_payload(const std::uint8_t* data, std::size_t size);
std::vector<std::uint8_t> encode_ack_payload(const Ack& message);
std::optional<Ack> decode_ack_payload(const std::uint8_t* data, std::size_t size);
std::vector<std::uint8_t> encode_error_payload(const ErrorMessage& message);
std::optional<ErrorMessage> decode_error_payload(const std::uint8_t* data, std::size_t size);

// 视觉侧常用的一发一收入口，避免调用方自己拼消息类型和槽位标志。
std::vector<std::uint8_t> make_control_snapshot_frame(
    std::uint16_t frame_seq, std::uint32_t timestamp_us,
    std::uint16_t message_seq, const ControlSnapshot& snapshot);
std::optional<SystemStatus> decode_system_status_frame(
    const std::vector<std::uint8_t>& frame);

}  // namespace diesel::platform::link

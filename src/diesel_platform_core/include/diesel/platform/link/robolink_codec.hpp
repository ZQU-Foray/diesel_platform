#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace diesel::platform::link {

/// @brief 候选槽位一条消息的编号、序号与原始载荷。
struct RoboLinkSlot {
    /// 消息类型（0x01 HELLO、0x10 SYSTEM_STATUS、0x20 CONTROL…）。
    std::uint8_t type = 0;
    /// 槽位标志；合法值是每类消息的白名单（见 codec 实现）。
    std::uint8_t flags = 0;
    /// 消息序号，按小端编码。
    std::uint16_t sequence = 0;
    /// 消息体字节，不含帧头与槽位头。
    std::vector<std::uint8_t> payload;
};

/**
 * @brief 视觉联调所需的控制快照（48 B 核心载荷）。
 *
 * 字段顺序和长度来自组织 `diesel_interfaces` 候选协议；角按 rad，角速度按 rad/s。
 * 载荷里全部字段都会编码，但接收端只认 `flags` 置位的子系统，其余字段是垃圾值。
 */
struct ControlSnapshot {
    /// 指令编号，由 `RoboLinkHostLink` 统一分配。
    std::uint32_t control_seq = 0;
    /// 命令来源（2 = 视觉/自瞄），合法取值见实现里的白名单。
    std::uint8_t source = 2;
    /// 期望使用模式。
    std::uint8_t mode = 2;
    /// 哪些控制部分有效：bit0 底盘、bit1 云台、bit2 摩擦轮、bit3 拨弹。
    std::uint16_t flags = 0;
    /// 底盘前进速度（m/s）。
    float chassis_vx = 0;
    /// 底盘横移速度（m/s）。
    float chassis_vy = 0;
    /// 底盘角速度（rad/s）。
    float chassis_wz = 0;
    /// v0.2 §4.7：世界系目标偏航角（rad），不是云台系相对角，也不是当前反馈角。
    float gimbal_yaw_rad = 0;
    /// v0.2 §4.7：世界系目标俯仰角（rad），口径同 `gimbal_yaw_rad`。
    float gimbal_pitch_rad = 0;

    /// 云台偏航角速度（rad/s）。
    float gimbal_yaw_rate = 0;
    /// 云台俯仰角速度（rad/s）。
    float gimbal_pitch_rate = 0;
    /// 摩擦轮转速（rad/s）。
    float friction_rads = 0;
    /// 拨弹轮转速（rad/s）。
    float feeder_rads = 0;
    /// 本快照的有效期提示（ms），由发送端填写。
    std::uint16_t validity_hint_ms = 0;
};

/**
 * @brief 解码后的控制快照。
 *
 * 载荷里的全部字段按位保留，`flags` 为 0 的子系统字段只是「垃圾值」，
 * 调用方必须按 `flags` 判断是否使用，不得直接读取。
 */
struct DecodedControlSnapshot {
    /// 已解码的 48 B 核心字段。
    ControlSnapshot snapshot;
    /// 载荷原始字节（≥ 48 B）。PC 不解释 offset 48 之后的扩展字段，
    /// 只做字节透传；见 decision.md「CONTROL 扩展载荷」条目。
    std::vector<std::uint8_t> raw;
};
/**
 * @brief SYSTEM_STATUS 的可选诊断尾部（24 B），只有载荷 ≥ 52 B 时存在。
 */
struct SystemDiagnostics {
    /// 累计收帧数。
    std::uint32_t rx_frames = 0;
    /// 累计发帧数。
    std::uint32_t tx_frames = 0;
    /// 累计 CRC 错误帧数。
    std::uint32_t crc_errors = 0;
    /// 接收溢出计数。
    std::uint16_t rx_overflow = 0;
    /// 因发送忙丢弃的帧数。
    std::uint16_t tx_busy_drop = 0;
    /// 因队列满丢弃的帧数。
    std::uint16_t queue_drop = 0;
    /// 事件队列当前深度。
    std::uint8_t event_queue_depth = 0;
};

/**
 * @brief 电控回传状态：核心 28 B，诊断尾部可选 24 B。
 */
struct SystemStatus {
    /// MCU 上电后的毫秒数。
    std::uint32_t uptime_ms = 0;
    /// 当前运行模式；未知值按 v0.2 §4.6 映射为 SAFETY。
    std::uint8_t mode = 0;
    /// 当前控制来源；未知值映射为 NONE。
    std::uint8_t control_source = 0;
    /// 安全状态；`1` = NORMAL，是进入 Active 的前提。
    std::uint8_t safety_state = 0;
    /// MCU 最近收到的控制序号。
    std::uint32_t last_rx_control_seq = 0;
    /// MCU 最近接受的控制序号。
    std::uint32_t last_accepted_control_seq = 0;
    /// MCU 最近实际生效的控制序号。
    std::uint32_t last_applied_control_seq = 0;
    /// 最近一条有效控制消息的年龄（ms）。
    std::uint16_t control_msg_age_ms = 0;
    /// MCU 侧看到的链路状态。
    std::uint8_t link_state = 0;
    /// 故障位图。
    std::uint32_t fault_flags = 0;
    /// 载荷 ≥ 52 B 时的诊断尾部；否则为空。
    std::optional<SystemDiagnostics> diagnostics;
};

/**
 * @brief 云台姿态反馈（36 B 载荷）。
 *
 * RoboLink v0.2 §4.8：云台系到世界系的姿态，四元数按 w,x,y,z 排列。
 * `attitude_valid == false` 时四元数与角速度都不得使用。
 */
struct GimbalAttitude {
    /// MCU 侧 IMU 采样时刻（µs）。
    std::uint32_t sample_time_us = 0;
    /// 单位四元数，顺序 w,x,y,z。
    std::array<float, 4> quaternion_wxyz{};
    /// 角速度（rad/s）。
    std::array<float, 3> gyro_rad_s{};
    /// IMU 状态码，由 MCU 定义。
    std::uint8_t imu_state = 0;
    /// 载荷内有效位；false 时上面两组数据无效。
    bool attitude_valid = false;
};

/// @brief 双端建链消息（HELLO），字段布局来自候选协议。
struct Hello {
    /// 协议主版本。
    std::uint8_t proto_ver_major = 2;
    /// 协议次版本。
    std::uint8_t proto_ver_minor = 0;
    /// 设备类型（1 = PC）。
    std::uint8_t device_type = 1;
    /// 固件版本。
    std::array<std::uint8_t, 3> fw_version{};
    /// 固件提交号短哈希。
    std::uint32_t git_short = 0;
    /// 能力位图；§4.1 bit n ⇔ Type n，双方按位与判断能力交集。
    std::uint64_t capabilities = 0;
    /// @brief 声明本端心跳周期（ms）；§4.1 要求 > 0（0 按默认 50 处理）。
    /// 取值 20 = `RoboLinkHostLink::kHeartbeatMs`（本仓常量，协议未规定默认值）。
    std::uint16_t heartbeat_period_ms = 20;
    /// 本端可接收的最大帧；§4.1 取值域 [96, 512]，512 为帧层整帧上限（§1.1）。
    std::uint16_t max_frame_bytes = 512;
    /// 设备标识摘要。
    std::uint32_t device_id_digest = 0;
};

/// @brief HELLO 的应答，携带协商结果。
struct HelloAck {
    /// 被应答的 HELLO 消息序号。
    std::uint16_t acked_msg_seq = 0;
    /// 协商后的协议主版本。
    std::uint8_t negotiated_major = 2;
    /// 0 = 接受，1 = 版本不兼容，2 = 无公共能力。
    std::uint8_t status = 0;
    /// @brief 本端心跳周期（ms）；§4.2 语义同 HELLO（§4.1，0 按默认 50 处理）。
    std::uint16_t heartbeat_period_ms = 20;
};

/// @brief 对已收到消息的确认；**不**刷新链路活性。
struct Ack {
    /// 被确认的消息类型。
    std::uint8_t acked_msg_type = 0;
    /// 被确认的消息序号。
    std::uint16_t acked_msg_seq = 0;
    /// 处理结果状态。
    std::uint8_t ack_state = 0;
    /// 失败时的错误码，0 表示成功。
    std::uint16_t error_code = 0;
};

/// @brief 错误通知。
struct ErrorMessage {
    /// 错误码，由发起方定义。
    std::uint16_t error_code = 0;
    /// 可选细节，最长 64 B，超出即拒收。
    std::vector<std::uint8_t> detail;
};

/**
 * @brief 编码一个完整帧，可包含多个槽位；空槽位集合表示零槽保活帧。
 *
 * 载荷长度按 RoboLink v0.2 §7.1「≥ 注册表最小长度」校验，超长尾部忽略；
 * 编码前执行与 `decode_frame` 同一套消息体校验（保留位、枚举白名单、bit=1 子系统浮点
 * 有限性），保证本机会发出的帧对端必然接受。
 *
 * @param frame_seq    帧序号，写入帧头。
 * @param timestamp_us 帧时间戳（µs），写入帧头。
 * @param slots        槽位列表，按顺序编码。
 * @return 完整帧字节。
 * @throws std::invalid_argument 任一槽位的消息体不合法。
 */
std::vector<std::uint8_t> encode_frame(std::uint16_t frame_seq, std::uint32_t timestamp_us,
                                       const std::vector<RoboLinkSlot>& slots);

/**
 * @brief 解码一个完整帧。
 *
 * 帧层 + 槽位层 + 消息体层（保留位、枚举白名单、bit=1 子系统浮点有限性）全量校验。
 *
 * @param frame 含帧头与 CRC 的完整帧字节。
 * @return 校验通过时返回槽位列表（零槽帧返回空列表）；任一层不合法返回 `std::nullopt`。
 */
std::optional<std::vector<RoboLinkSlot>> decode_frame(const std::vector<std::uint8_t>& frame);

/**
 * @brief 单槽位便捷入口。
 * @param frame_seq    帧序号。
 * @param timestamp_us 帧时间戳（µs）。
 * @param slot         唯一的槽位。
 * @return 完整帧字节。
 * @throws std::invalid_argument 槽位消息体不合法。
 */
std::vector<std::uint8_t> encode_single_slot_frame(std::uint16_t frame_seq,
                                                   std::uint32_t timestamp_us,
                                                   const RoboLinkSlot& slot);

/**
 * @brief 解出恰好含一个槽位的帧里的那个槽位。
 * @param frame 帧解析器给出的完整帧；本函数仍独立复核长度与 CRC。
 * @return 恰好一个合法槽位时返回它；槽位数为 0 或 >1、或帧不合法时返回 `std::nullopt`。
 */
std::optional<RoboLinkSlot> decode_single_slot_frame(const std::vector<std::uint8_t>& frame);

/**
 * @brief 编码 CONTROL_SNAPSHOT 的 48 B 核心载荷。
 *
 * 只负责载荷，不直接打开 USB，也不读取自瞄模块的 C++ 结构体。
 *
 * @param snapshot 控制快照。
 * @return 48 B 载荷。
 * @throws std::invalid_argument 枚举越界或 bit=1 子系统出现非有限浮点。
 */
std::vector<std::uint8_t> encode_control_snapshot_payload(const ControlSnapshot& snapshot);

/**
 * @brief 解码 CONTROL_SNAPSHOT 载荷。
 *
 * 接受 ≥ 48 B（§7.1：超长字段忽略，扩展字节原样放进 `DecodedControlSnapshot::raw`）。
 * 拒收条件：offset 46 保留位非 0、`flags` 已知位之外非 0、bit=1 子系统浮点非有限。
 *
 * @param data 载荷起始地址。
 * @param size 载荷字节数。
 * @return 合法时返回快照；否则 `std::nullopt`。
 */
std::optional<DecodedControlSnapshot> decode_control_snapshot_payload(const std::uint8_t* data,
                                                                      std::size_t size);

/**
 * @brief 解码 SYSTEM_STATUS 载荷。
 *
 * 接受 ≥ 28 B 的核心载荷；≥ 52 B 时再读 24 B 诊断尾部。
 * 未知枚举按 v0.2 §4.6 映射（mode→SAFETY、source→NONE、safety→2），不拒收；
 * offset 7 保留字节非 0 拒收；诊断尾部 offset 47 与 48..51 保留字节忽略。
 *
 * @param data 载荷起始地址。
 * @param size 载荷字节数。
 * @return 合法时返回状态；否则 `std::nullopt`。
 */
std::optional<SystemStatus> decode_system_status_payload(const std::uint8_t* data,
                                                         std::size_t size);
/**
 * @brief 解码 GIMBAL_ATTITUDE 载荷（36 B）。
 *
 * `attitude_valid` 为 false 时不得使用四元数与角速度。
 *
 * @param data 载荷起始地址。
 * @param size 载荷字节数，不足 36 拒收。
 * @return 合法时返回姿态；否则 `std::nullopt`。
 */
std::optional<GimbalAttitude> decode_gimbal_attitude_payload(const std::uint8_t* data,
                                                             std::size_t size);

// 握手、确认、错误与心跳载荷只处理字段，不处理发送周期和重连状态机
// （那部分在 RoboLinkHostLink）。

/// @brief 编码 HELLO 载荷。@return 26 B 载荷。@throws std::invalid_argument 消息体不合法。
std::vector<std::uint8_t> encode_hello_payload(const Hello& message);

/// @brief 解码 HELLO 载荷。@return 合法时返回消息；长度不足或字段越界时 `std::nullopt`。
std::optional<Hello> decode_hello_payload(const std::uint8_t* data, std::size_t size);

/// @brief 编码 HELLO_ACK 载荷。@return 8 B 载荷。@throws std::invalid_argument 消息体不合法。
std::vector<std::uint8_t> encode_hello_ack_payload(const HelloAck& message);

/// @brief 解码 HELLO_ACK 载荷。@return 合法时返回消息；否则 `std::nullopt`。
std::optional<HelloAck> decode_hello_ack_payload(const std::uint8_t* data, std::size_t size);

/// @brief 编码 ACK 载荷。@return 7 B 载荷。@throws std::invalid_argument 消息体不合法。
std::vector<std::uint8_t> encode_ack_payload(const Ack& message);

/// @brief 解码 ACK 载荷。@return 合法时返回消息；否则 `std::nullopt`。
std::optional<Ack> decode_ack_payload(const std::uint8_t* data, std::size_t size);

/// @brief 编码 ERROR 载荷。@return 2..66 B（2 B 错误码 + 最多 64 B 细节）。
/// @throws std::invalid_argument 细节超过 64 B。
std::vector<std::uint8_t> encode_error_payload(const ErrorMessage& message);

/// @brief 解码 ERROR 载荷。@return 合法时返回消息；否则 `std::nullopt`。
std::optional<ErrorMessage> decode_error_payload(const std::uint8_t* data, std::size_t size);

/**
 * @brief 视觉侧常用的一发一收入口：直接拼出只含 CONTROL_SNAPSHOT 的单槽帧。
 *
 * 避免调用方自己拼消息类型和槽位标志。
 *
 * @param frame_seq    帧序号。
 * @param timestamp_us 帧时间戳（µs）。
 * @param message_seq  消息序号。
 * @param snapshot     控制快照。
 * @return 完整帧字节（72 B）。
 * @throws std::invalid_argument 快照不合法。
 */
std::vector<std::uint8_t> make_control_snapshot_frame(std::uint16_t frame_seq,
                                                      std::uint32_t timestamp_us,
                                                      std::uint16_t message_seq,
                                                      const ControlSnapshot& snapshot);
/**
 * @brief 直接从整帧里取出 SYSTEM_STATUS，省掉调用方自己找槽位。
 * @param frame 完整帧字节。
 * @return 帧内无合法 SYSTEM_STATUS 槽位时返回 `std::nullopt`。
 */
std::optional<SystemStatus> decode_system_status_frame(const std::vector<std::uint8_t>& frame);

} // namespace diesel::platform::link

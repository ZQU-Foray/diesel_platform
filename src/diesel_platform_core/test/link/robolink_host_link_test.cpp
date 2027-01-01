#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdint>
#include <fcntl.h>
#include <functional>
#include <limits>
#include <pty.h>
#include <unistd.h>
#include <vector>

#include <gtest/gtest.h>

#include "diesel/platform/link/robolink_codec.hpp"
#include "diesel/platform/link/robolink_crc.hpp"
#include "diesel/platform/link/robolink_host_link.hpp"

namespace {

namespace link = diesel::platform::link;

// 真实 pty 是面向终端的：不关回显时，写入 master 的字节会被 slave 侧回灌给 PC，
// 把发送的帧「反射」回来，使链路无端收到自己发出的帧。测试夹具按终端驱动的方式
// 关闭回显（tcsetattr），而不是改动 UsbCdcPort 的生产行为。
struct TerminalPair {
    int master = -1;
    int slave = -1;
    char path[128]{};

    // master 必须是独立的非阻塞 fd：否则读到无数据时会永久挂起。非阻塞在打开前就设好，
    // 与链路设备何时打开无关（`open()` 用 O_NONBLOCK 打开 slave 时会把共享同一文件的
    // master 一起变成非阻塞，反过来不成立）。
    bool open() {
        if (::openpty(&master, &slave, nullptr, nullptr, nullptr) != 0)
            return false;
        const int flags = ::fcntl(master, F_GETFL);
        if (flags < 0 || ::fcntl(master, F_SETFL, flags | O_NONBLOCK) != 0)
            return false;
        termios term{};
        if (::tcgetattr(slave, &term) != 0)
            return false;
        // 只关回显：否则写入 master 的字节会被回灌，测试会收到自己发出的帧。
        // 本 pty 的 iflag/oflag 出厂就没有 ILCR/ICRNL/OPOST（cfmakeraw 之前已实测），
        // 二进制载荷不需要额外转换开关；对 master 调 tcsetattr 会丢数据，见
        // test/link/data/README.md「pty 行为实测」。
        term.c_lflag &= static_cast<tcflag_t>(~ECHO);   // c_lflag: ECHO 位
        term.c_lflag &= static_cast<tcflag_t>(~ICANON); // c_lflag: ICANON 位
        if (::tcsetattr(slave, TCSANOW, &term) != 0)
            return false;
        return ::ttyname_r(slave, path, sizeof(path)) == 0;
    }

    ~TerminalPair() {
        if (master >= 0)
            ::close(master);
        if (slave >= 0)
            ::close(slave);
    }
};

// 从 master 读空当前所有可读字节。必须先把帧全部读走，否则后续写入的字节会堆在
// pty 缓冲区里，被当成「更早的一帧」解析出槽位数错位。
std::vector<std::uint8_t> drain(int master) {
    std::vector<std::uint8_t> bytes;
    std::array<std::uint8_t, 512> buffer{};
    while (true) {
        const ssize_t count = ::read(master, buffer.data(), buffer.size());
        if (count > 0) {
            bytes.insert(bytes.end(), buffer.begin(), buffer.begin() + count);
            continue;
        }
        if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            break;
        if (count < 0 && errno == EINTR)
            continue;
        break;
    }
    return bytes;
}

// 按黄金向量文件的整帧编码格式把 PC → MCU 的槽位写成真实字节。
std::vector<std::uint8_t> encode_host_slot(std::uint8_t type, std::uint8_t flags,
                                           std::uint16_t sequence,
                                           std::vector<std::uint8_t> payload) {
    link::RoboLinkSlot slot;
    slot.type = type;
    slot.flags = flags;
    slot.sequence = sequence;
    slot.payload = std::move(payload);
    return link::encode_single_slot_frame(10, 1000, slot);
}

// 按 §2 重算尾 4 字节 CRC（用于手工改写载荷字段后的帧）。
std::vector<std::uint8_t> recompute_crc(std::vector<std::uint8_t> frame) {
    const std::uint32_t crc = link::crc32_iso_hdlc(frame.data(), frame.size() - 4);
    for (unsigned index = 0; index < 4; ++index) {
        frame[frame.size() - 4 + index] = static_cast<std::uint8_t>(crc >> (8 * index));
    }
    return frame;
}

void send_bytes(int master, const std::vector<std::uint8_t>& bytes) {
    ASSERT_FALSE(bytes.empty());
    ASSERT_EQ(::write(master, bytes.data(), bytes.size()), static_cast<ssize_t>(bytes.size()));
}

void send_hello_ack(int master, std::uint16_t acked_sequence, std::uint8_t status = 0) {
    link::HelloAck ack;
    ack.acked_msg_seq = acked_sequence;
    ack.status = status;
    ack.heartbeat_period_ms = 20;
    send_bytes(master, encode_host_slot(0x02, 0x0C, 0, link::encode_hello_ack_payload(ack)));
}

void send_status(int master, std::uint32_t uptime_ms, std::uint8_t safety_state) {
    std::vector<std::uint8_t> payload(28, 0);
    for (unsigned index = 0; index < 4; ++index) {
        payload[index] = static_cast<std::uint8_t>(uptime_ms >> (8 * index));
    }
    payload[6] = safety_state;
    send_bytes(master, encode_host_slot(0x10, 0x00, 0, payload));
}

std::vector<std::uint8_t> attitude_payload() {
    std::vector<std::uint8_t> payload(36, 0);
    // v0.2：sample_time_us 占 offset 0..3，四元数从 offset 4 开始（w 在 4..7）。
    payload[6] = 0x80; // q_w = 0x3F800000 = 1.0f
    payload[7] = 0x3F;
    payload[32] = 1; // §4.8 imu_state = IMU_READY（0..2）
    payload[33] = 1; // §4.8 flags bit0 = ATTITUDE_VALID（载荷 offset 32）
    return payload;
}

void send_attitude(int master) {
    send_bytes(master, encode_host_slot(0x30, 0x00, 0, attitude_payload()));
}

// 只发送 PC → MCU 的 ACK 槽位（可被固件判活误认的那类帧）。
void send_ack(int master) {
    link::Ack ack;
    ack.acked_msg_type = 0x20;
    ack.acked_msg_seq = 0;
    send_bytes(master, encode_host_slot(0x04, 0x08, 0, link::encode_ack_payload(ack)));
}

// 走完握手进入 Ready；返回后 pty 缓冲已读空。
void handshake(link::RoboLinkHostLink& host, int master, std::uint64_t now_ms) {
    ASSERT_EQ(host.step(now_ms), link::HostLinkState::HelloPending);
    drain(master);
    send_hello_ack(master, 0);
    EXPECT_EQ(host.step(now_ms),
              link::HostLinkState::Ready); // 辅助函数无法用 ASSERT_* 中断调用方。
    if (host.state() != link::HostLinkState::Ready) {
        ADD_FAILURE() << "握手进入 Ready 失败，状态=" << static_cast<int>(host.state());
    }
    drain(master);
}

link::ControlSnapshot gimbal_only_control() {
    link::ControlSnapshot control;
    control.flags = 0x0002;
    control.gimbal_yaw_rad = 0.1f;
    control.gimbal_pitch_rad = -0.05f;
    return control;
}

TEST(RoboLinkHostLink, HandshakeStatusControlAndTimeout) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);

    EXPECT_EQ(host.step(0), link::HostLinkState::HelloPending);
    const auto hello_bytes = drain(terminal.master);
    const auto hello_slot = link::decode_single_slot_frame(hello_bytes);
    ASSERT_TRUE(hello_slot.has_value());
    EXPECT_EQ(hello_slot->type, 0x01u);
    EXPECT_EQ(hello_slot->flags, 0x04u);
    const auto hello =
        link::decode_hello_payload(hello_slot->payload.data(), hello_slot->payload.size());
    ASSERT_TRUE(hello.has_value());
    EXPECT_EQ(hello->device_type, 1u);
    // §4.1 bit n ⇔ Type n：PC 声明本仓实际处理的消息，含 CONTROL_SNAPSHOT（位 32）。
    EXPECT_NE(hello->capabilities & (std::uint64_t{1} << 0x20), 0u);
    EXPECT_NE(hello->capabilities & (std::uint64_t{1} << 0x30), 0u);
    EXPECT_EQ(hello->capabilities & (std::uint64_t{1} << 0x22), 0u);

    link::ControlSnapshot control = gimbal_only_control();
    host.set_control_enabled(true);               // Debug / Release 都可放行（2027-01-01）。
    EXPECT_FALSE(host.queue_control(control, 0)); // 握手前不能发送控制。
    EXPECT_EQ(host.last_control_error(), "link not active");

    send_hello_ack(terminal.master, hello_slot->sequence);
    EXPECT_EQ(host.step(1), link::HostLinkState::Ready);
    drain(terminal.master);
    EXPECT_FALSE(host.queue_control(control, 1)); // 状态尚未回读。

    send_status(terminal.master, 1000, 0); // safety_state=0：未接受过快照也照样进 Active。
    EXPECT_EQ(host.step(2), link::HostLinkState::Active);
    ASSERT_TRUE(host.latest_status().has_value());
    EXPECT_EQ(host.latest_status()->safety_state, 0u);
    drain(terminal.master);

    send_status(terminal.master, 1010, 1); // 回读变为 PC 控制中：链路仍 Active。
    EXPECT_EQ(host.step(2), link::HostLinkState::Active);

    send_attitude(terminal.master);
    EXPECT_EQ(host.step(2), link::HostLinkState::Active);
    ASSERT_TRUE(host.latest_attitude().has_value());
    EXPECT_TRUE(host.latest_attitude()->attitude.attitude_valid);
    EXPECT_EQ(host.latest_attitude()->attitude.quaternion_wxyz[0], 1.0f);
    EXPECT_EQ(host.latest_attitude()->frame_timestamp_us, 1000u);
    EXPECT_EQ(host.latest_attitude()->received_at_ms, 2u);
    drain(terminal.master);
    send_status(terminal.master, 1020, 1); // 控制帧之前的判活回读。

    EXPECT_TRUE(host.queue_control(control, 3)) << host.last_control_error();
    EXPECT_EQ(host.step(3), link::HostLinkState::Active);
    const auto control_bytes = drain(terminal.master);
    ASSERT_EQ(control_bytes.size(), 72u);
    const auto sent = link::decode_single_slot_frame(control_bytes);
    ASSERT_TRUE(sent.has_value());
    EXPECT_EQ(sent->type, 0x20u);
    EXPECT_EQ(sent->payload[0], 0u); // 本连接第一条控制序号由链路分配为 0。

    // §5.1：判活只认 STATUS 类帧。500 ms 内无任何合法帧时断链；用 501 ms 前的
    // 501 ms-1 仍在门限内，501 ms 判定超时。
    EXPECT_EQ(host.step(503), link::HostLinkState::Disconnected);
    EXPECT_FALSE(port.is_open());
    EXPECT_FALSE(host.latest_status().has_value());
    EXPECT_FALSE(host.latest_attitude().has_value());
    EXPECT_FALSE(host.queue_control(control, 503));
    EXPECT_EQ(host.last_control_error(), "link not active");
}

// B5-3 判活：ACK / HEARTBEAT 不是 STATUS 类帧，不能把链路维持为 Active。
TEST(RoboLinkHostLink, AckAndHeartbeatDoNotKeepLinkActive) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);
    handshake(host, terminal.master, 0);
    send_status(terminal.master, 1000, 1);
    ASSERT_EQ(host.step(1), link::HostLinkState::Active);
    drain(terminal.master);

    // 只回 ACK、不发 STATUS：ACK 能刷新「任意合法帧」的活性，但 STATUS 判活一过门限
    // 就必须断链。上一帧 STATUS 在 1 ms 收到，门限用 >=：499 ms 仍 Active（距 498 ms），
    // 501 ms（距 500 ms）满一个判活周期即断——与期间收到多少 ACK 无关。
    send_ack(terminal.master);
    EXPECT_EQ(host.step(300), link::HostLinkState::Active);
    drain(terminal.master);
    send_ack(terminal.master);
    EXPECT_EQ(host.step(499), link::HostLinkState::Active);
    drain(terminal.master);
    EXPECT_EQ(host.step(501), link::HostLinkState::Disconnected);
    EXPECT_FALSE(host.latest_status().has_value());
    EXPECT_FALSE(host.queue_control(gimbal_only_control(), 502));
    EXPECT_EQ(host.last_control_error(), "control gate disabled"); // 闸门关闭时优先报告
    // 断链后需要等到重开间隔 kOpenRetryMs（200 ms）过去才会重新打开串口。
    EXPECT_EQ(host.step(702), link::HostLinkState::HelloPending);
}

// B5-3 进/维持：进入 Active 须 0x10（safety_state 不参与，见 2027-01-01 决策）；
// 0x30 能维持 Active，但不会把 Ready 推进到 Active。
TEST(RoboLinkHostLink, AttitudeDoesNotEnterActiveButKeepsItAlive) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);

    handshake(host, terminal.master, 0);

    // 只有 0x30：Ready 不会升级为 Active。
    send_attitude(terminal.master);
    EXPECT_EQ(host.step(1), link::HostLinkState::Ready);
    drain(terminal.master);

    // 0x10（safety_state=0）：照样进入 Active。
    send_status(terminal.master, 1000, 0);
    EXPECT_EQ(host.step(1), link::HostLinkState::Active);
    drain(terminal.master);

    // 之后每 200 ms 只有 0x30：维持 Active，但状态回读停发超过 500 ms 时按 §5.1
    // 重新握手（HelloPending），因此窗口取在 500 ms 判活门限之内。
    for (std::uint64_t now = 200; now <= 400; now += 200) {
        send_attitude(terminal.master);
        const auto state = host.step(now);
        if (state != link::HostLinkState::Active) {
            ADD_FAILURE() << "只发 0x30 在 " << now << " ms 掉出了 Active";
            break;
        }
        drain(terminal.master);
    }
    EXPECT_EQ(host.state(), link::HostLinkState::Active);
}

// 2027-01-01：safety_state / last_applied_control_seq 只表示 PC 控制是否生效，不驱动链路状态。
// 下位机在没接受过快照前报 safety_state=0；主机若等它等于 1 才进 Active、进了 Active 才发
// 控制快照，就会互相等死（电控联调反馈）。
TEST(RoboLinkHostLink, SafetyStateReadbackDoesNotDriveLinkState) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);
    handshake(host, terminal.master, 0);

    link::ControlSnapshot control;
    control.flags = 0x0001;
    control.chassis_vx = 0.2f;
    host.set_control_enabled(true);
    EXPECT_FALSE(host.queue_control(control, 1)); // 还没有状态帧，不能进 Active。
    EXPECT_EQ(host.last_control_error(), "link not active");
    drain(terminal.master);

    send_status(terminal.master, 1000, 0); // 未收到快照：safety_state=0。
    ASSERT_EQ(host.step(1), link::HostLinkState::Active);
    ASSERT_TRUE(host.latest_status().has_value());
    EXPECT_EQ(host.latest_status()->safety_state, 0u);
    EXPECT_EQ(host.latest_status()->last_applied_control_seq, 0u);
    drain(terminal.master);

    // 是否允许下发只由安全闸和链路状态决定；生效与否由上层读回判断。
    EXPECT_TRUE(host.queue_control(control, 2)) << host.last_control_error();
    EXPECT_EQ(host.step(2), link::HostLinkState::Active);
    drain(terminal.master);

    // 回读控制失联（2）/ 急停（3）也不把链路踢出 Active；掉线只看 STATUS 判活。
    send_status(terminal.master, 1100, 2);
    EXPECT_EQ(host.step(3), link::HostLinkState::Active);
    ASSERT_TRUE(host.latest_status().has_value());
    EXPECT_EQ(host.latest_status()->safety_state, 2u);
    drain(terminal.master);
    send_status(terminal.master, 1200, 3);
    EXPECT_EQ(host.step(4), link::HostLinkState::Active);
    ASSERT_TRUE(host.latest_status().has_value());
    EXPECT_EQ(host.latest_status()->safety_state, 3u);
}

// B5-5 能力分支：MCU 主动 HELLO 必须得到 HELLO_ACK；版本 / 能力 / 方向异常走各自分支。
// 用例内的每个分支单独使用一条链路：HELLO 是事件帧，链路不会因它重新握手。
TEST(RoboLinkHostLink, McuHelloGetsAckAndErrorBranches) {
    link::Hello mcu_hello;
    mcu_hello.proto_ver_major = 2;
    mcu_hello.device_type = 0;
    mcu_hello.heartbeat_period_ms = 20;
    mcu_hello.max_frame_bytes = 512;
    for (const unsigned type : {1u, 2u, 3u, 4u, 5u, 16u, 32u}) { // MCU 常见能力位
        mcu_hello.capabilities |= std::uint64_t{1} << type;
    }
    // §4.2 HELLO_ACK.heartbeat_period_ms ∈ [1,65535]：MCU 用 0 表示「按默认 50 ms」，
    // 这里取解码后的生效值 50，否则主机回 HELLO_ACK 时编码器会正确地拒绝它。
    mcu_hello.heartbeat_period_ms = 50;

    // 1) 正常 MCU HELLO：PC 回 HELLO_ACK(status=0)，但不因此进入 Ready。
    {
        TerminalPair terminal;
        ASSERT_TRUE(terminal.open());
        ::usleep(5000);
        link::UsbCdcPort port(terminal.path);
        link::RoboLinkHostLink host(port);
        ASSERT_EQ(host.step(0), link::HostLinkState::HelloPending);
        drain(terminal.master);
        send_bytes(terminal.master,
                   encode_host_slot(0x01, 0x04, 7, link::encode_hello_payload(mcu_hello)));
        EXPECT_EQ(host.step(1), link::HostLinkState::HelloPending);
        const auto reply = drain(terminal.master);
        const auto reply_slot = link::decode_single_slot_frame(reply);
        ASSERT_TRUE(reply_slot.has_value()) << "对 MCU HELLO 必须回一条帧";
        ASSERT_EQ(reply_slot->type, 0x02u);
        const auto reply_ack =
            link::decode_hello_ack_payload(reply_slot->payload.data(), reply_slot->payload.size());
        ASSERT_TRUE(reply_ack.has_value());
        EXPECT_EQ(reply_ack->acked_msg_seq, 7u);
        EXPECT_EQ(reply_ack->status, 0u);
        EXPECT_EQ(reply_ack->negotiated_major, 2u);
    }

    // 2) 大版本不兼容：HELLO_ACK(status=1)。
    {
        TerminalPair terminal;
        ASSERT_TRUE(terminal.open());
        ::usleep(5000);
        link::UsbCdcPort port(terminal.path);
        link::RoboLinkHostLink host(port);
        ASSERT_EQ(host.step(0), link::HostLinkState::HelloPending);
        drain(terminal.master);
        // §4.1 版本字节位于载荷 offset 0/1（整帧 offset 20/21）；offset 14/15 是槽位头，
        // 改那里等于伪造槽位类型，会被 decode_frame 在消息层之前拒掉。编码器只发 v0.2，
        // 手工改写后重算 CRC。
        auto frame_v1 = encode_host_slot(0x01, 0x04, 8, link::encode_hello_payload(mcu_hello));
        frame_v1[20] = 1;
        frame_v1[21] = 2;
        send_bytes(terminal.master, recompute_crc(frame_v1));
        EXPECT_EQ(host.step(1), link::HostLinkState::HelloPending);
        const auto reply = drain(terminal.master);
        const auto reply_slot = link::decode_single_slot_frame(reply);
        ASSERT_TRUE(reply_slot.has_value());
        ASSERT_EQ(reply_slot->type, 0x02u);
        const auto reply_ack =
            link::decode_hello_ack_payload(reply_slot->payload.data(), reply_slot->payload.size());
        ASSERT_TRUE(reply_ack.has_value());
        EXPECT_EQ(reply_ack->acked_msg_seq, 8u);
        EXPECT_EQ(reply_ack->status, 1u);
    }

    // 3) HELLO 帧层合法、但能力与 PC 无交集：回 HELLO_ACK(status=2)。
    // decode_frame 按 B5-2 会在消息层拒收「帧层合法但载荷字段违规」的 HELLO
    // （例如 device_type=2），主机看不到该槽位，也就无从针对它回 ERROR；所以
    // 「回 ERROR」的覆盖点是「主机收到了完整 HELLO、但语义不接受」。能力无交集
    // 是唯一既走得到主机分支、又只坏一处的合法样本（黄金向量 hello_bad_device_type
    // 同时坏了 device_type/hb/max_frame，不能当单点样本用）。
    {
        TerminalPair terminal;
        ASSERT_TRUE(terminal.open());
        ::usleep(5000);
        link::UsbCdcPort port(terminal.path);
        link::RoboLinkHostLink host(port);
        ASSERT_EQ(host.step(0), link::HostLinkState::HelloPending);
        drain(terminal.master);
        link::Hello no_common;
        no_common.device_type = 0;
        no_common.heartbeat_period_ms = 50;
        no_common.max_frame_bytes = 512;
        no_common.capabilities = std::uint64_t{1} << 50; // PC 不处理的类型
        const auto payload = link::encode_hello_payload(no_common);
        ASSERT_TRUE(link::decode_hello_payload(payload.data(), payload.size()).has_value());
        send_bytes(terminal.master, encode_host_slot(0x01, 0x04, 11, payload));
        EXPECT_EQ(host.step(1), link::HostLinkState::HelloPending);
        const auto reply = drain(terminal.master);
        const auto reply_slot = link::decode_single_slot_frame(reply);
        ASSERT_TRUE(reply_slot.has_value());
        ASSERT_EQ(reply_slot->type, 0x02u);
        const auto reply_ack =
            link::decode_hello_ack_payload(reply_slot->payload.data(), reply_slot->payload.size());
        ASSERT_TRUE(reply_ack.has_value());
        EXPECT_EQ(reply_ack->acked_msg_seq, 11u);
        EXPECT_EQ(reply_ack->status, 2u); // §4.2 NO_COMMON_CAPABILITY
    }
}

// B5-4 安全闸：默认关闭时任何控制都不会下发。
TEST(RoboLinkHostLink, ControlGateIsClosedByDefault) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);

    EXPECT_FALSE(host.control_enabled());
    handshake(host, terminal.master, 0);
    send_status(terminal.master, 1000, 1);
    ASSERT_EQ(host.step(1), link::HostLinkState::Active);
    drain(terminal.master);

    EXPECT_FALSE(host.queue_control(gimbal_only_control(), 2));
    EXPECT_EQ(host.last_control_error(), "control gate disabled");
    EXPECT_EQ(host.step(2), link::HostLinkState::Active);
    EXPECT_TRUE(drain(terminal.master).empty()) << "闸门关闭时不应写出控制帧";
}

// B5-8 契约：非法快照不抛异常穿透 bool 契约，而是返回 false 并记录原因。
TEST(RoboLinkHostLink, InvalidSnapshotReturnsFalseInsteadOfThrowing) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);
    handshake(host, terminal.master, 0);
    send_status(terminal.master, 1000, 1);
    ASSERT_EQ(host.step(1), link::HostLinkState::Active);
    drain(terminal.master);
    host.set_control_enabled(true);

    link::ControlSnapshot bad;
    bad.flags = 0x0002;
    bad.gimbal_yaw_rad = std::numeric_limits<float>::quiet_NaN();
    EXPECT_NO_THROW({ EXPECT_FALSE(host.queue_control(bad, 2)); });
    EXPECT_FALSE(host.last_control_error().empty());

    link::ControlSnapshot bad_source;
    bad_source.source = 9; // §4.7 控制源只有 0..4
    EXPECT_FALSE(host.queue_control(bad_source, 2));
    EXPECT_FALSE(host.last_control_error().empty());

    // 失败后序号不应前进：合法快照仍然以 control_seq=0 发出。
    EXPECT_TRUE(host.queue_control(gimbal_only_control(), 2));
    EXPECT_EQ(host.step(2), link::HostLinkState::Active);
    const auto bytes = drain(terminal.master);
    ASSERT_EQ(bytes.size(), 72u);
    EXPECT_EQ(bytes[20], 0u); // 帧头 14 + 槽位头 6 + control_seq 低字节
}

// B5-5 能力分支 + B5-8 退避：HelloPending 期间 HELLO 按 500 ms 起步指数退避重发。
TEST(RoboLinkHostLink, HelloRetryBacksOffExponentially) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000);
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);

    ASSERT_EQ(host.step(0), link::HostLinkState::HelloPending);
    drain(terminal.master);

    // 1) 对端持续回合法帧（不解释），握手推进不了：每 400 ms 一条 HEARTBEAT 让 PC 侧
    //    在「收到任意合法帧重置退避」口径下按初始 500 ms 轮询 HELLO。
    const auto mcu_reply =
        link::encode_single_slot_frame(0, 0, link::RoboLinkSlot{0x03, 0x00, 0, {}});
    std::vector<std::uint64_t> sent_at;
    std::uint64_t next_reply = 400;
    for (std::uint64_t now = 1; now <= 2500; now += 10) {
        if (now >= next_reply) {
            send_bytes(terminal.master, mcu_reply);
            next_reply = now + 400;
        }
        host.step(now);
        const auto bytes = drain(terminal.master);
        if (bytes.size() >= 50 && bytes[14] == 0x01)
            sent_at.push_back(now);
    }
    // 一旦收到应答就重置为 500 ms：501 / 1001 / 1501 / 2001 ms（10 ms 栅格）。
    constexpr std::array<std::uint64_t, 4> kExpectedSentAt{501, 1001, 1501, 2001};
    ASSERT_GE(sent_at.size(), kExpectedSentAt.size());
    for (std::size_t index = 0; index < kExpectedSentAt.size(); ++index) {
        EXPECT_EQ(sent_at[index], kExpectedSentAt[index]) << "第 " << index << " 次 HELLO 时刻";
    }
}

// B5-5 能力分支：MCU HELLO 声明不含 PC 能力的位图 → HELLO_ACK(status=2)，停在 HelloPending。
TEST(RoboLinkHostLink, McuHelloWithoutCommonCapabilityIsRejected) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);
    ASSERT_EQ(host.step(0), link::HostLinkState::HelloPending);
    drain(terminal.master);

    link::Hello mcu_hello;
    mcu_hello.proto_ver_major = 2;
    mcu_hello.device_type = 0;
    mcu_hello.heartbeat_period_ms = 20;
    mcu_hello.max_frame_bytes = 512;
    mcu_hello.capabilities = std::uint64_t{1} << 50; // 只声明 PC 不处理的类型
    send_bytes(terminal.master,
               encode_host_slot(0x01, 0x04, 3, link::encode_hello_payload(mcu_hello)));
    EXPECT_EQ(host.step(1), link::HostLinkState::HelloPending);
    const auto reply = drain(terminal.master);
    const auto slot = link::decode_single_slot_frame(reply);
    ASSERT_TRUE(slot.has_value());
    ASSERT_EQ(slot->type, 0x02u);
    const auto ack = link::decode_hello_ack_payload(slot->payload.data(), slot->payload.size());
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, 2u);
}

// B5-5 能力分支：MCU HELLO 的方向字段必须是下位机（0），否则回 ERROR(DIRECTION_VIOLATION)。
TEST(RoboLinkHostLink, McuHelloFromWrongDirectionGetsError) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);
    ASSERT_EQ(host.step(0), link::HostLinkState::HelloPending);
    drain(terminal.master);

    link::Hello mcu_hello;
    mcu_hello.proto_ver_major = 2;
    mcu_hello.device_type = 1; // 声明自己是 PC，方向错误
    mcu_hello.heartbeat_period_ms = 20;
    mcu_hello.max_frame_bytes = 512;
    mcu_hello.capabilities = std::uint64_t{1} << 1;
    send_bytes(terminal.master,
               encode_host_slot(0x01, 0x04, 5, link::encode_hello_payload(mcu_hello)));
    EXPECT_EQ(host.step(1), link::HostLinkState::HelloPending);
    const auto reply = drain(terminal.master);
    const auto slot = link::decode_single_slot_frame(reply);
    ASSERT_TRUE(slot.has_value());
    ASSERT_EQ(slot->type, 0x05u);
    const auto error = link::decode_error_payload(slot->payload.data(), slot->payload.size());
    ASSERT_TRUE(error.has_value());
    EXPECT_EQ(error->error_code, 4u); // §4.4/§4.5 DIRECTION_VIOLATION
}

// B5-5 能力分支：HELLO_ACK 携带拒绝状态时 PC 停留在 HelloPending 并回告对端。
TEST(RoboLinkHostLink, HelloAckRejectionKeepsHelloPending) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    ::usleep(5000); // 等内核把 termios 应用到 pty 两端的输出队列（实测有延迟）。
    link::UsbCdcPort port(terminal.path);
    link::RoboLinkHostLink host(port);
    ASSERT_EQ(host.step(0), link::HostLinkState::HelloPending);
    drain(terminal.master);

    send_hello_ack(terminal.master, 0, 1); // 版本不兼容
    EXPECT_EQ(host.step(1), link::HostLinkState::HelloPending);
    drain(terminal.master);
    drain(terminal.master);
    send_hello_ack(terminal.master, 0, 2); // 能力无交集
    EXPECT_EQ(host.step(2), link::HostLinkState::HelloPending);

    send_hello_ack(terminal.master, 99); // 不是本次 HELLO 的应答
    EXPECT_EQ(host.step(3), link::HostLinkState::HelloPending);
}

} // namespace

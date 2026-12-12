#include <array>
#include <cstdint>
#include <gtest/gtest.h>
#include <pty.h>
#include <unistd.h>

#include "diesel/platform/link/robolink_byte_channel.hpp"
#include "diesel/platform/link/robolink_frame.hpp"

namespace {

struct TerminalPair {
    int master = -1;
    int slave = -1;
    char path[128]{};

    bool open() {
        return ::openpty(&master, &slave, nullptr, nullptr, nullptr) == 0 &&
               ::ttyname_r(slave, path, sizeof(path)) == 0;
    }

    ~TerminalPair() {
        if (master >= 0)
            ::close(master);
        if (slave >= 0)
            ::close(slave);
    }
};

TEST(RoboLinkByteChannel, SendsFrameThroughDeviceBytes) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    diesel::platform::link::UsbCdcPort port(terminal.path);
    ASSERT_TRUE(port.open());
    diesel::platform::link::RoboLinkByteChannel channel(port);
    const auto frame = diesel::platform::link::make_keepalive_frame(1, 100);
    const std::vector<std::uint8_t> bytes(frame.begin(), frame.end());

    ASSERT_TRUE(channel.queue_frame(bytes));
    // 新帧接管发送缓冲：queue_frame 只校验帧本身，写队列为空即接受，
    // 「未发完的旧帧是否覆盖」由 RoboLinkHostLink::queue_control 的 "write pending" 把关。
    ASSERT_TRUE(channel.queue_frame(bytes));
    EXPECT_TRUE(channel.has_pending_write());
    EXPECT_EQ(channel.flush_once(), static_cast<ssize_t>(bytes.size()));
    EXPECT_FALSE(channel.has_pending_write());

    std::array<std::uint8_t, 18> received{};
    ASSERT_EQ(::read(terminal.master, received.data(), received.size()),
              static_cast<ssize_t>(received.size()));
    EXPECT_EQ(received, frame);
}

TEST(RoboLinkByteChannel, ReceivesFrameAcrossTwoReads) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    diesel::platform::link::UsbCdcPort port(terminal.path);
    ASSERT_TRUE(port.open());
    diesel::platform::link::RoboLinkByteChannel channel(port);
    const auto frame = diesel::platform::link::make_keepalive_frame(2, 200);

    ASSERT_EQ(::write(terminal.master, frame.data(), 5), 5);
    EXPECT_TRUE(channel.receive_once().empty());
    ASSERT_EQ(::write(terminal.master, frame.data() + 5, frame.size() - 5),
              static_cast<ssize_t>(frame.size() - 5));
    const auto received = channel.receive_once();
    ASSERT_EQ(received.size(), 1u);
    EXPECT_EQ(received[0], (std::vector<std::uint8_t>{frame.begin(), frame.end()}));
}

TEST(RoboLinkByteChannel, RefusesCorruptedOutgoingFrame) {
    TerminalPair terminal;
    ASSERT_TRUE(terminal.open());
    diesel::platform::link::UsbCdcPort port(terminal.path);
    ASSERT_TRUE(port.open());
    diesel::platform::link::RoboLinkByteChannel channel(port);
    const auto frame = diesel::platform::link::make_keepalive_frame(3, 300);
    std::vector<std::uint8_t> bad(frame.begin(), frame.end());
    bad[8] ^= 1;
    EXPECT_FALSE(channel.queue_frame(bad));
}

} // namespace

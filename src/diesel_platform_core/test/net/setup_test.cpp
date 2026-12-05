#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "diesel/platform/net/setup.hpp"

namespace diesel::platform::net {
namespace {

class FakeBackend final : public NetBackend {
  public:
    BackendKind kind() const override {
        return BackendKind::kNetlink;
    }

    Result<void> ensure_bridge(const std::string& bridge) override {
        return record("ensure_bridge " + bridge);
    }
    Result<void> set_slave(const std::string& iface, const std::string& bridge) override {
        return record("set_slave " + iface + " " + bridge);
    }
    Result<void> clear_slave(const std::string& iface) override {
        return record("clear_slave " + iface);
    }
    Result<void> set_up(const std::string& name) override {
        return record("set_up " + name);
    }
    Result<void> set_down(const std::string& name) override {
        return record("set_down " + name);
    }
    Result<void> delete_bridge(const std::string& bridge) override {
        return record("delete_bridge " + bridge);
    }
    Result<void> set_mtu(const std::string& name, std::uint32_t mtu) override {
        return record("set_mtu " + name + " " + std::to_string(mtu));
    }
    Result<void> add_ipv4(const std::string& name, const Ipv4& ip, std::uint8_t prefix) override {
        return record("add_ipv4 " + name + " " + ip.to_string() + "/" +
                      std::to_string(static_cast<int>(prefix)));
    }
    Result<void> remove_ipv4(const std::string& name, const Ipv4& ip, std::uint8_t prefix) override {
        return record("remove_ipv4 " + name + " " + ip.to_string() + "/" +
                      std::to_string(static_cast<int>(prefix)));
    }

    std::vector<std::string> calls;
    /// 命中该前缀的调用返回失败（用于验证回滚）。
    std::string fail_prefix;

  private:
    Result<void> record(const std::string& call) {
        calls.push_back(call);
        if (!fail_prefix.empty() && call.rfind(fail_prefix, 0) == 0) {
            return Error{ErrorCode::kInternal, "注入失败: " + call};
        }
        return Result<void>();
    }
};

InterfaceInfo make_iface(std::string name, LinkRole role, bool up, bool carrier,
                         std::string master = {}) {
    InterfaceInfo info;
    info.name = std::move(name);
    info.role = role;
    info.up = up;
    info.carrier = carrier;
    info.master = std::move(master);
    return info;
}

Topology topology_with_port() {
    Topology topology;
    topology.interfaces.push_back(make_iface("eth0", LinkRole::kEthernet, true, true));
    return topology;
}

Ipv4 ip_of(const char* text) {
    const auto parsed = Ipv4::parse(text);
    return parsed.value_or(Ipv4{});
}

TEST(SetupTest, PlansFullBootstrap) {
    NetIntent intent{"eth0", "br-lidar", ip_of("192.168.1.51"), 24, std::nullopt, false};
    const auto planned = plan_link(intent, topology_with_port());
    ASSERT_TRUE(planned.ok());
    ASSERT_EQ(planned.value().size(), 4U);
    // B6-1：先拉起桥，再挂物理口——桥 down 时 enslave 会被内核拒绝。
    EXPECT_EQ(planned.value()[0].operation, "ensure_bridge");
    EXPECT_EQ(planned.value()[1].operation, "set_up");
    EXPECT_EQ(planned.value()[2].operation, "set_slave");
    EXPECT_EQ(planned.value()[3].operation, "add_ipv4");
    ASSERT_TRUE(planned.value()[3].address.has_value());
    EXPECT_EQ(planned.value()[3].address->to_string(), "192.168.1.51");
    EXPECT_EQ(planned.value()[3].prefix, 24);
}

TEST(SetupTest, PlansNothingWhenAlreadyConfigured) {
    Topology topology;
    auto bridge = make_iface("br-lidar", LinkRole::kBridge, true, true);
    bridge.addresses.emplace_back(ip_of("192.168.1.51"), 24);
    topology.interfaces.push_back(bridge);
    topology.interfaces.push_back(make_iface("eth0", LinkRole::kEthernet, true, true, "br-lidar"));

    NetIntent intent{"eth0", "br-lidar", ip_of("192.168.1.51"), 24, std::nullopt, false};
    const auto planned = plan_link(intent, topology);
    ASSERT_TRUE(planned.ok());
    EXPECT_TRUE(planned.value().empty());
}

TEST(SetupTest, RejectsBadIntent) {
    NetIntent empty_iface{"", "br-lidar", ip_of("192.168.1.51"), 24, std::nullopt, false};
    EXPECT_FALSE(plan_link(empty_iface, topology_with_port()).ok());

    NetIntent same{"eth0", "eth0", std::nullopt, 24, std::nullopt, false};
    EXPECT_FALSE(plan_link(same, topology_with_port()).ok());

    NetIntent missing{"eth9", "br-lidar", std::nullopt, 24, std::nullopt, false};
    const auto planned = plan_link(missing, topology_with_port());
    ASSERT_FALSE(planned.ok());
    EXPECT_EQ(planned.error().code, ErrorCode::kDeviceNotFound);

    NetIntent bad_prefix{"eth0", "br-lidar", ip_of("192.168.1.51"), 33, std::nullopt, false};
    EXPECT_FALSE(plan_link(bad_prefix, topology_with_port()).ok());

    Topology bridge_as_port;
    bridge_as_port.interfaces.push_back(make_iface("br0", LinkRole::kBridge, true, true));
    NetIntent bridge_iface{"br0", "br-lidar", std::nullopt, 24, std::nullopt, false};
    EXPECT_FALSE(plan_link(bridge_iface, bridge_as_port).ok());
}

TEST(SetupTest, DryRunDoesNotTouchBackend) {
    NetIntent intent{"eth0", "br-lidar", ip_of("192.168.1.51"), 24, std::nullopt, false};
    FakeBackend backend;
    const auto report = ensure_link(intent, topology_with_port(), backend, true);
    ASSERT_TRUE(report.ok());
    EXPECT_TRUE(report.value().ok);
    EXPECT_TRUE(report.value().dry_run);
    EXPECT_EQ(report.value().planned.size(), 4U);
    EXPECT_TRUE(report.value().applied.empty());
    EXPECT_TRUE(backend.calls.empty());
}

TEST(SetupTest, AppliesPlannedActionsInOrder) {
    NetIntent intent{"eth0", "br-lidar", ip_of("192.168.1.51"), 24, std::nullopt, false};
    FakeBackend backend;
    const auto report = ensure_link(intent, topology_with_port(), backend);
    ASSERT_TRUE(report.ok());
    EXPECT_TRUE(report.value().ok);
    ASSERT_EQ(backend.calls.size(), 4U);
    EXPECT_EQ(backend.calls[0], "ensure_bridge br-lidar");
    EXPECT_EQ(backend.calls[1], "set_up br-lidar");
    EXPECT_EQ(backend.calls[2], "set_slave eth0 br-lidar");
    EXPECT_EQ(backend.calls[3], "add_ipv4 br-lidar 192.168.1.51/24");
    EXPECT_EQ(report.value().backend, BackendKind::kNetlink);
}

TEST(SetupTest, RollsBackOnFailure) {
    NetIntent intent{"eth0", "br-lidar", ip_of("192.168.1.51"), 24, std::nullopt, false};
    FakeBackend backend;
    backend.fail_prefix = "set_slave";
    const auto report = ensure_link(intent, topology_with_port(), backend);
    ASSERT_TRUE(report.ok());
    EXPECT_FALSE(report.value().ok);
    ASSERT_FALSE(report.value().errors.empty());
    // B6-1：已完成 ensure_bridge、set_up；set_slave 失败后逆序回滚 set_down → delete_bridge，
    // 不留下一座新创建但空着（且仍 up）的桥。
    EXPECT_EQ(backend.calls.back(), "delete_bridge br-lidar");
    EXPECT_NE(std::find(backend.calls.begin(), backend.calls.end(), "delete_bridge br-lidar"),
              backend.calls.end());
    EXPECT_EQ(report.value().applied.size(), 2U);
}

TEST(SetupTest, WarnsWhenPortHasNoCarrier) {
    Topology topology;
    topology.interfaces.push_back(make_iface("eth0", LinkRole::kEthernet, true, false));
    NetIntent intent{"eth0", "br-lidar", std::nullopt, 24, std::nullopt, false};
    FakeBackend backend;
    const auto report = ensure_link(intent, topology, backend, true);
    ASSERT_TRUE(report.ok());
    ASSERT_EQ(report.value().warnings.size(), 1U);
    EXPECT_NE(report.value().warnings[0].find("没有载波"), std::string::npos);
}

TEST(SetupTest, PlansMtuActionsInOrder) {
    NetIntent intent{"eth0", "br-camera", ip_of("169.254.209.1"), 16, std::nullopt, false};
    intent.mtu = 9014;
    const auto planned = plan_link(intent, topology_with_port());
    ASSERT_TRUE(planned.ok());
    ASSERT_EQ(planned.value().size(), 6U);
    // B6-1：桥 MTU 必须先于物理口 MTU 与 set_slave（ip-link(8) Bridge Caveats）。
    EXPECT_EQ(planned.value()[2].operation, "set_mtu");
    EXPECT_EQ(planned.value()[2].target, "br-camera");
    EXPECT_EQ(planned.value()[2].mtu, 9014U);
    EXPECT_EQ(planned.value()[3].operation, "set_mtu");
    EXPECT_EQ(planned.value()[3].target, "eth0");
    EXPECT_EQ(planned.value()[3].mtu, 9014U);
    EXPECT_EQ(planned.value()[4].operation, "set_slave");
    EXPECT_EQ(planned.value()[5].operation, "add_ipv4");
}

TEST(SetupTest, SkipsMtuWhenAlreadyMatched) {
    Topology topology;
    auto bridge = make_iface("br-camera", LinkRole::kBridge, true, true);
    bridge.mtu = 9014;
    bridge.addresses.emplace_back(ip_of("169.254.209.1"), 16);
    auto port = make_iface("eth0", LinkRole::kEthernet, true, true, "br-camera");
    port.mtu = 9014;
    topology.interfaces = {bridge, port};

    NetIntent intent{"eth0", "br-camera", ip_of("169.254.209.1"), 16, std::nullopt, false};
    intent.mtu = 9014;
    const auto planned = plan_link(intent, topology);
    ASSERT_TRUE(planned.ok());
    EXPECT_TRUE(planned.value().empty());
}

TEST(SetupTest, RejectsCrossBridgeReassign) {
    Topology topology;
    topology.interfaces.push_back(
        make_iface("eth0", LinkRole::kEthernet, true, true, "br-lidar"));
    NetIntent intent{"eth0", "br-camera", std::nullopt, 24, std::nullopt, false};
    const auto planned = plan_link(intent, topology);
    ASSERT_FALSE(planned.ok());
    EXPECT_EQ(planned.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(planned.error().message.find("br-lidar"), std::string::npos);
    EXPECT_NE(planned.error().message.find("br-camera"), std::string::npos);
    EXPECT_NE(planned.error().message.find("allow_reassign_master"), std::string::npos);
}

TEST(SetupTest, AllowsCrossBridgeReassignWhenRequested) {
    Topology topology;
    topology.interfaces.push_back(
        make_iface("eth0", LinkRole::kEthernet, true, true, "br-lidar"));
    NetIntent intent{"eth0", "br-camera", std::nullopt, 24, std::nullopt, false};
    intent.allow_reassign_master = true;
    const auto planned = plan_link(intent, topology);
    ASSERT_TRUE(planned.ok());
    ASSERT_FALSE(planned.value().empty());
    ASSERT_GE(planned.value().size(), 2U);
    EXPECT_EQ(planned.value()[1].operation, "set_up");
    EXPECT_EQ(planned.value()[1].target, "br-camera");
    EXPECT_EQ(planned.value()[2].operation, "set_slave");
    EXPECT_EQ(planned.value()[2].target, "eth0");
    ASSERT_TRUE(planned.value()[2].previous_master.has_value());
    EXPECT_EQ(*planned.value()[2].previous_master, "br-lidar");
}

TEST(SetupTest, MtuFailureDegradesToWarning) {
    NetIntent intent{"eth0", "br-lidar", ip_of("192.168.1.51"), 24, std::nullopt, false};
    intent.mtu = 9014;
    FakeBackend backend;
    backend.fail_prefix = "set_mtu";
    const auto report = ensure_link(intent, topology_with_port(), backend);
    ASSERT_TRUE(report.ok());
    EXPECT_TRUE(report.value().ok);
    ASSERT_FALSE(report.value().warnings.empty());
    EXPECT_NE(report.value().warnings[0].find("可能丢包"), std::string::npos);
    // 软失败不进回滚链：地址配置仍应执行完成。
    EXPECT_EQ(backend.calls.back(), "add_ipv4 br-lidar 192.168.1.51/24");
}

} // namespace
} // namespace diesel::platform::net

TEST(SetupTest, LinkReadyChecksMasterCarrierAndAddress) {
    diesel::platform::net::Topology topology;
    diesel::platform::net::InterfaceInfo bridge;
    bridge.name = "br-lidar";
    bridge.role = diesel::platform::net::LinkRole::kBridge;
    bridge.up = true;
    bridge.carrier = true;
    bridge.addresses.emplace_back(*diesel::platform::net::Ipv4::parse("192.168.1.51"), 24);
    diesel::platform::net::InterfaceInfo port;
    port.name = "enp0s31f6";
    port.role = diesel::platform::net::LinkRole::kEthernet;
    port.up = true;
    port.master = "br-lidar";
    topology.interfaces = {bridge, port};

    const auto ip = *diesel::platform::net::Ipv4::parse("192.168.1.51");
    EXPECT_TRUE(diesel::platform::net::link_ready(topology, "enp0s31f6", "br-lidar", ip));
    // 前缀过短（/8）不算就绪：说明 IP 配在了错误的掩码上。
    EXPECT_FALSE(diesel::platform::net::link_ready(topology, "enp0s31f6", "br-lidar", ip, 25));

    topology.interfaces[0].carrier = false;
    EXPECT_FALSE(diesel::platform::net::link_ready(topology, "enp0s31f6", "br-lidar", ip));
    topology.interfaces[0].carrier = true;

    topology.interfaces[1].master.clear();
    EXPECT_FALSE(diesel::platform::net::link_ready(topology, "enp0s31f6", "br-lidar", ip));
}

TEST(SetupTest, LinkReadyChecksMtu) {
    diesel::platform::net::Topology topology;
    diesel::platform::net::InterfaceInfo bridge;
    bridge.name = "br-camera";
    bridge.role = diesel::platform::net::LinkRole::kBridge;
    bridge.up = true;
    bridge.carrier = true;
    bridge.mtu = 1500;
    bridge.addresses.emplace_back(*diesel::platform::net::Ipv4::parse("169.254.209.1"), 16);
    diesel::platform::net::InterfaceInfo port;
    port.name = "enp0s13f0u1";
    port.role = diesel::platform::net::LinkRole::kEthernet;
    port.up = true;
    port.master = "br-camera";
    port.mtu = 1500;
    topology.interfaces = {bridge, port};

    const auto ip = *diesel::platform::net::Ipv4::parse("169.254.209.1");
    EXPECT_FALSE(diesel::platform::net::link_ready(topology, "enp0s13f0u1", "br-camera", ip, 16,
                                                  9014));

    topology.interfaces[0].mtu = 9014;
    EXPECT_FALSE(diesel::platform::net::link_ready(topology, "enp0s13f0u1", "br-camera", ip, 16,
                                                  9014));
    topology.interfaces[1].mtu = 9014;
    EXPECT_TRUE(diesel::platform::net::link_ready(topology, "enp0s13f0u1", "br-camera", ip, 16,
                                                 9014));

    // 0 表示探测未读到，按未知处理而不是判定失败。
    topology.interfaces[0].mtu = 0;
    topology.interfaces[1].mtu = 0;
    EXPECT_TRUE(diesel::platform::net::link_ready(topology, "enp0s13f0u1", "br-camera", ip, 16,
                                                 9014));
}

TEST(SetupTest, LinkReadyWithoutHostIpOnlyChecksCarrier) {
    diesel::platform::net::Topology topology;
    diesel::platform::net::InterfaceInfo bridge;
    bridge.name = "br-camera";
    bridge.role = diesel::platform::net::LinkRole::kBridge;
    bridge.up = true;
    bridge.carrier = true;
    diesel::platform::net::InterfaceInfo port;
    port.name = "enp0s13f0u1";
    port.role = diesel::platform::net::LinkRole::kEthernet;
    port.up = true;
    port.master = "br-camera";
    topology.interfaces = {bridge, port};

    EXPECT_TRUE(
        diesel::platform::net::link_ready(topology, "enp0s13f0u1", "br-camera"));
    topology.interfaces[0].carrier = false;
    EXPECT_FALSE(
        diesel::platform::net::link_ready(topology, "enp0s13f0u1", "br-camera"));
}

TEST(SetupTest, ReplacesStaleAddressInSameSubnet) {
    diesel::platform::net::Topology topology;
    diesel::platform::net::InterfaceInfo bridge;
    bridge.name = "br-lidar";
    bridge.role = diesel::platform::net::LinkRole::kBridge;
    bridge.up = true;
    bridge.carrier = true;
    bridge.addresses.emplace_back(*diesel::platform::net::Ipv4::parse("192.168.1.99"), 24);
    diesel::platform::net::InterfaceInfo port;
    port.name = "eth0";
    port.role = diesel::platform::net::LinkRole::kEthernet;
    port.up = true;
    port.carrier = true;
    port.master = "br-lidar";
    topology.interfaces = {bridge, port};

    diesel::platform::net::NetIntent intent;
    intent.iface = "eth0";
    intent.bridge = "br-lidar";
    intent.host_ip = diesel::platform::net::Ipv4::parse("192.168.1.51");
    intent.prefix = 24;

    const auto planned = diesel::platform::net::plan_link(intent, topology);
    ASSERT_TRUE(planned.ok()) << planned.error().message;
    ASSERT_EQ(planned.value().size(), 2U);
    EXPECT_EQ(planned.value()[0].operation, "remove_ipv4");
    EXPECT_EQ(planned.value()[0].address->to_string(), "192.168.1.99");
    EXPECT_EQ(planned.value()[1].operation, "add_ipv4");

    diesel::platform::net::FakeBackend backend;
    const auto report = diesel::platform::net::ensure_link(intent, topology, backend, false);
    ASSERT_TRUE(report.ok()) << report.error().message;
    ASSERT_EQ(backend.calls.size(), 2U);
    EXPECT_EQ(backend.calls[0], "remove_ipv4 br-lidar 192.168.1.99/24");
    EXPECT_EQ(backend.calls[1], "add_ipv4 br-lidar 192.168.1.51/24");
}

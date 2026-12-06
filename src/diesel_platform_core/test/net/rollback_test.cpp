#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "diesel/platform/net/nm_backend.hpp"
#include "diesel/platform/net/process.hpp"
#include "diesel/platform/net/setup.hpp"

namespace diesel::platform::net {
namespace {

/// 支持精确注入的可编程假后端：按调用文本前缀或调用序号注入失败。
class ScriptedBackend final : public NetBackend {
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
    Result<void> delete_bridge(const std::string& bridge) override {
        return record("delete_bridge " + bridge);
    }
    Result<void> set_up(const std::string& name) override {
        return record("set_up " + name);
    }
    Result<void> set_down(const std::string& name) override {
        return record("set_down " + name);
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
    /// 命中该前缀的调用返回失败。
    std::string fail_prefix;
    /// 同前缀的第几次调用才失败（1 起算；0 表示同前缀全部失败）。
    int fail_on_hit = 0;
    /// 首个注入失败之后，命中该前缀的调用也失败（模拟回滚本身失败）。
    std::string undo_fail_prefix;

  private:
    Result<void> record(const std::string& call) {
        calls.push_back(call);
        if (!fail_prefix.empty() && call.rfind(fail_prefix, 0) == 0) {
            ++hits;
            if (fail_on_hit == 0 || hits == fail_on_hit) {
                failed = true;
                return Error{ErrorCode::kInternal, "注入失败: " + call};
            }
        }
        if (failed && !undo_fail_prefix.empty() && call.rfind(undo_fail_prefix, 0) == 0) {
            return Error{ErrorCode::kInternal, "回滚注入失败: " + call};
        }
        return Result<void>();
    }

    bool failed = false;
    int hits = 0;
};

InterfaceInfo make_iface(std::string name, LinkRole role, bool up, bool carrier,
                         std::string master = {}, std::uint32_t mtu = 1500) {
    InterfaceInfo info;
    info.name = std::move(name);
    info.role = role;
    info.up = up;
    info.carrier = carrier;
    info.master = std::move(master);
    info.mtu = mtu;
    return info;
}

Ipv4 ip_of(const char* text) {
    return Ipv4::parse(text).value_or(Ipv4{});
}

/// 空拓扑：桥不存在、端口不在任何桥上，使规划包含全部动作。
Topology bare_topology() {
    Topology topology;
    topology.interfaces.push_back(make_iface("eth0", LinkRole::kEthernet, true, true));
    return topology;
}

NetIntent full_intent() {
    NetIntent intent{"eth0", "br-camera", ip_of("169.254.209.1"), 16, std::nullopt, false};
    intent.mtu = 9014;
    return intent;
}

TEST(RollbackStackTest, AppliesInFixedOrder) {
    // B6-1：桥 MTU → 物理口 MTU → set_slave，桥 MTU 必须在 set_slave 之前。
    const auto planned = plan_link(full_intent(), bare_topology());
    ASSERT_TRUE(planned.ok());
    std::vector<std::string> ops;
    for (const auto& action : planned.value()) {
        ops.push_back(action.operation + " " + action.target);
    }
    const std::vector<std::string> expected{
        "ensure_bridge br-camera", "set_up br-camera", "set_mtu br-camera",
        "set_mtu eth0",            "set_slave eth0",   "add_ipv4 br-camera",
    };
    EXPECT_EQ(ops, expected);
    EXPECT_FALSE(planned.value()[4].previous_master.has_value());
}

TEST(RollbackStackTest, ReassignRecordsPreviousMaster) {
    Topology topology;
    topology.interfaces.push_back(make_iface("eth0", LinkRole::kEthernet, true, true, "br-old"));
    topology.interfaces.push_back(make_iface("br-old", LinkRole::kBridge, true, true));
    auto intent = full_intent();
    intent.allow_reassign_master = true;
    const auto planned = plan_link(intent, topology);
    ASSERT_TRUE(planned.ok());
    const auto it = std::find_if(planned.value().begin(), planned.value().end(),
                                 [](const LinkAction& action) {
                                     return action.operation == "set_slave";
                                 });
    ASSERT_NE(it, planned.value().end());
    ASSERT_TRUE(it->previous_master.has_value());
    EXPECT_EQ(*it->previous_master, "br-old");
}

TEST(RollbackStackTest, FailedAddIpv4UndoesWholeChain) {
    // 典型现场：规划全绿，最后一步加地址失败 → 必须逆序撤销已执行的每一步。
    ScriptedBackend backend;
    backend.fail_prefix = "add_ipv4";
    const auto report = ensure_link(full_intent(), bare_topology(), backend);
    ASSERT_TRUE(report.ok());
    EXPECT_FALSE(report.value().ok);
    ASSERT_FALSE(report.value().errors.empty());
    EXPECT_EQ(backend.calls.back(), "delete_bridge br-camera");
    // 桥由 ensure_bridge 新建，快照里没有它的原 MTU → 登记为「无法撤销」；
    // 新建桥的 set_up 也不需要 set_down（桥本身会被 delete_bridge 删掉）。
    const std::vector<std::string> undo(backend.calls.begin() + 6, backend.calls.end());
    const std::vector<std::string> expected{
        "clear_slave eth0",
        "set_mtu eth0 1500",
        "delete_bridge br-camera",
    };
    EXPECT_EQ(undo, expected);
}

TEST(RollbackStackTest, RollbackIsIdempotentWhenReplayed) {
    // 上层重试时会把同一份 intent 再跑一遍：失败与回滚已经撤干净，
    // 第二次执行的动作序列必须与第一次完全一致（不残留半套配置，
    // 也不会因为「已经改过」而少做或多做）。
    // 选加地址失败：它既让执行段保持最长，又不会触发 MTU 的降级分支
    //（set_mtu 失败是 warning + continue，整轮仍是「成功」）。
    ScriptedBackend first;
    first.fail_prefix = "add_ipv4";
    const auto failed = ensure_link(full_intent(), bare_topology(), first);
    ASSERT_TRUE(failed.ok());
    ASSERT_FALSE(failed.value().ok);

    ScriptedBackend second;
    second.fail_prefix = "add_ipv4";
    const auto again = ensure_link(full_intent(), bare_topology(), second);
    ASSERT_TRUE(again.ok());
    EXPECT_FALSE(again.value().ok);
    EXPECT_EQ(first.calls, second.calls);
    // 两次都停在同一个失败点，且都以 delete_bridge 收尾：说明回滚是可重放的。
    ASSERT_FALSE(first.calls.empty());
    EXPECT_EQ(first.calls.back(), "delete_bridge br-camera");
    EXPECT_EQ(second.calls.back(), "delete_bridge br-camera");
}

TEST(RollbackStackTest, FailedSlaveRestoresPreviousBridge) {
    // 抢桥场景：把端口从 br-old 抢到 br-camera 时失败，桥侧已经改过 MTU，
    // 回滚必须逐项撤销，且绝不能把端口 clear_slave 成裸网卡。
    Topology topology;
    topology.interfaces.push_back(make_iface("eth0", LinkRole::kEthernet, true, true, "br-old"));
    topology.interfaces.push_back(make_iface("br-old", LinkRole::kBridge, true, true));
    auto intent = full_intent();
    intent.allow_reassign_master = true;
    ScriptedBackend backend;
    backend.fail_prefix = "set_slave";
    const auto report = ensure_link(intent, topology, backend);
    ASSERT_TRUE(report.ok());
    EXPECT_FALSE(report.value().ok);
    const std::vector<std::string> expected{
        "ensure_bridge br-camera",  "set_up br-camera", "set_mtu br-camera 9014",
        "set_mtu eth0 9014",        "set_slave eth0 br-camera",
        "set_mtu eth0 1500",        "delete_bridge br-camera",
    };
    EXPECT_EQ(backend.calls, expected);
    EXPECT_EQ(std::count(backend.calls.begin(), backend.calls.end(), "clear_slave eth0"), 0);
}

TEST(RollbackStackTest, FirstFailureLeavesNothingToUndo) {
    // 第一个动作就失败：不得对不存在的桥做任何撤销。
    ScriptedBackend backend;
    backend.fail_prefix = "ensure_bridge";
    const auto report = ensure_link(full_intent(), bare_topology(), backend);
    ASSERT_TRUE(report.ok());
    EXPECT_FALSE(report.value().ok);
    ASSERT_EQ(backend.calls.size(), 1U);
    EXPECT_EQ(backend.calls[0], "ensure_bridge br-camera");
    EXPECT_TRUE(report.value().applied.empty());
}

TEST(RollbackStackTest, UndoFailureIsReportedNotFatal) {
    // 回滚本身失败：必须记警告并继续撤销剩余步骤，不覆盖原始错误。
    ScriptedBackend backend;
    backend.fail_prefix = "add_ipv4";
    backend.undo_fail_prefix = "delete_bridge";
    const auto report = ensure_link(full_intent(), bare_topology(), backend);
    ASSERT_TRUE(report.ok());
    EXPECT_FALSE(report.value().ok);
    ASSERT_FALSE(report.value().errors.empty());
    EXPECT_EQ(report.value().errors[0].code, ErrorCode::kInternal);
    EXPECT_EQ(backend.calls.back(), "delete_bridge br-camera");
    const auto warning = std::find_if(report.value().warnings.begin(),
                                      report.value().warnings.end(),
                                      [](const std::string& text) {
                                          return text.find("回滚失败") != std::string::npos;
                                      });
    EXPECT_NE(warning, report.value().warnings.end());
}

TEST(RollbackStackTest, MtuFailureIsDegradedWarningWithoutUndo) {
    ScriptedBackend backend;
    backend.fail_prefix = "set_mtu";
    backend.fail_on_hit = 1; // 第一个 MTU（桥）失败
    const auto report = ensure_link(full_intent(), bare_topology(), backend);
    ASSERT_TRUE(report.ok());
    EXPECT_TRUE(report.value().ok);
    ASSERT_FALSE(report.value().warnings.empty());
    EXPECT_NE(report.value().warnings[0].find("可能丢包"), std::string::npos);
    // 失败的动作不进回滚栈：成功路径下不应出现任何 set_mtu 撤销。
    const auto undo_mtu = std::count_if(backend.calls.begin(), backend.calls.end(),
                                        [](const std::string& call) {
                                            return call == "set_mtu eth0 1500";
                                        });
    EXPECT_EQ(undo_mtu, 0);
}

TEST(RollbackStackTest, RejectsZeroPrefix) {
    NetIntent intent{"eth0", "br-camera", ip_of("169.254.209.1"), 0, std::nullopt, false};
    const auto planned = plan_link(intent, bare_topology());
    ASSERT_FALSE(planned.ok());
    EXPECT_EQ(planned.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(planned.error().message.find("1–32"), std::string::npos);
    // 边界：1 与 32 仍合法。
    intent.prefix = 1;
    EXPECT_TRUE(plan_link(intent, bare_topology()).ok());
    intent.prefix = 32;
    EXPECT_TRUE(plan_link(intent, bare_topology()).ok());
}

/// 记录命令的假 ProcessRunner：不执行任何真实命令，只按 argv 回放输出。
class RecordingRunner final : public ProcessRunner {
  public:
    Result<ProcessOutput> run(const std::vector<std::string>& argv) override {
        calls.push_back(argv);
        ProcessOutput output;
        output.exit_code = 0;
        if (argv.size() >= 2 && argv[1] == "--version") {
            output.out = "nmcli 工具，版本 1.36.6\n";
        } else if (argv.size() >= 5 && argv[4] == "general") {
            // network_manager_available 探测：nmcli -t -f RUNNING general
            output.out = "running\n";
        } else if (argv.size() > 7 && argv[6] == "connection" && argv[7] == "show") {
            // list_connections：适配层会在 argv[1] 插入 `--colors no`
            output.out =
                "diesel-eth0-slave:1111-aaaa:bridge-slave:eth0\n"
                "br-camera:2222-bbbb:bridge:br-camera\n";
        }
        return output;
    }

    std::vector<std::vector<std::string>> calls;
};

std::string join(const std::vector<std::string>& argv) {
    std::string text;
    for (const auto& item : argv) {
        if (!text.empty()) {
            text += ' ';
        }
        text += item;
    }
    return text;
}

TEST(RollbackStackTest, NetworkManagerSupportsUndoOperations) {
    RecordingRunner runner;
    auto backend = make_network_manager_backend(runner);
    ASSERT_TRUE(backend.ok());
    ASSERT_TRUE(backend.value()->set_down("br-camera").ok());
    ASSERT_TRUE(backend.value()->delete_bridge("br-camera").ok());
    // 2 条探测命令（--version、RUNNING）之后才轮到业务命令。
    ASSERT_EQ(runner.calls.size(), 8U);
    EXPECT_EQ(join(runner.calls[2]), "nmcli --colors no -t -f NAME,UUID,TYPE,DEVICE connection show");
    EXPECT_EQ(join(runner.calls[3]), "nmcli --colors no connection down br-camera");
    EXPECT_EQ(join(runner.calls[4]), "nmcli --colors no connection modify br-camera autoconnect no");
    EXPECT_EQ(join(runner.calls[6]), "nmcli --colors no connection down br-camera");
    EXPECT_EQ(join(runner.calls[7]), "nmcli --colors no connection delete br-camera");
}

} // namespace
} // namespace diesel::platform::net

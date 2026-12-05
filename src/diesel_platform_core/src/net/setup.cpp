#include "diesel/platform/net/setup.hpp"

#include <algorithm>
#include <sstream>

#include "diesel/platform/net/netlink_backend.hpp"
#include "diesel/platform/net/nm_backend.hpp"
#include "diesel/platform/net/process.hpp"

namespace diesel::platform::net {
namespace {

const InterfaceInfo* find_bridge(const Topology& topology, const std::string& name) {
    const InterfaceInfo* info = topology.find(name);
    return info != nullptr && info->role == LinkRole::kBridge ? info : nullptr;
}

bool has_address(const InterfaceInfo* info, const Ipv4& ip, std::uint8_t prefix) {
    if (info == nullptr) {
        return false;
    }
    return std::any_of(info->addresses.begin(), info->addresses.end(),
                       [&ip, prefix](const auto& entry) {
                           return entry.second == prefix && entry.first.octets == ip.octets;
                       });
}

std::string action_detail(const NetIntent& intent, const LinkAction& action) {
    std::ostringstream stream;
    stream << action.operation << " " << action.target;
    if (action.operation == "add_ipv4" && intent.host_ip.has_value()) {
        stream << " " << intent.host_ip->to_string() << "/" << static_cast<int>(intent.prefix);
    }
    return stream.str();
}

/// @brief 构造一个动作（避免聚合初始化漏填字段）。
LinkAction make_action(std::string operation, std::string target, std::string detail) {
    LinkAction action;
    action.operation = std::move(operation);
    action.target = std::move(target);
    action.detail = std::move(detail);
    return action;
}

/// @brief MTU 校验：0 表示探测未读到，按未知处理而不是判定失败。
bool mtu_satisfies(const InterfaceInfo* info, std::optional<std::uint32_t> min_mtu) {
    if (!min_mtu.has_value() || info == nullptr || info->mtu == 0) {
        return true;
    }
    return info->mtu >= *min_mtu;
}

bool valid_mtu(std::uint32_t mtu) {
    // Linux 允许的最小 MTU（IPv4 最小重组缓冲 576）；上限是 16 位字段。
    return mtu >= 576 && mtu <= 65535;
}

/// @brief 一个已执行动作及其撤销方法（逆操作栈的元素）。
struct UndoStep {
    LinkAction action;
};

/// @brief 执行一个动作，成功后把它的逆操作压入撤销栈。
///
/// 撤销所需的「原值」一律取自本次探测快照（topology），不二次探测：失败路径上
/// 再探测可能因为权限或设备已消失而失败，反而丢失可撤销的信息。
Result<void> apply_and_record(const NetIntent& intent, const LinkAction& action,
                              NetBackend& backend, const Topology& topology,
                              std::vector<UndoStep>& undo) {
    if (action.operation == "ensure_bridge") {
        auto result = backend.ensure_bridge(action.target);
        if (result.ok()) {
            undo.push_back({make_action("delete_bridge", action.target,
                                        "删除本次创建的桥 " + action.target)});
        }
        return result;
    }
    if (action.operation == "set_slave") {
        auto result = backend.set_slave(intent.iface, intent.bridge);
        if (result.ok()) {
            if (action.previous_master.has_value()) {
                LinkAction restore = make_action("set_slave", intent.iface,
                                                 "把 " + intent.iface + " 挂回 " +
                                                     *action.previous_master);
                restore.previous_master = *action.previous_master;
                undo.push_back({restore});
            } else {
                undo.push_back({make_action("clear_slave", intent.iface,
                                            "把 " + intent.iface + " 从 " + intent.bridge +
                                                " 摘下")});
            }
        }
        return result;
    }
    if (action.operation == "set_up") {
        const InterfaceInfo* target = topology.find(action.target);
        auto result = backend.set_up(action.target);
        // 新建的桥执行前并不存在，「原状态」就是不存在，由 delete_bridge 撤销，
        // 不要再补一个 set_down（顺序上会先 down 再删，纯属噪声）。
        const bool existed_before = target != nullptr;
        if (result.ok() && existed_before && !target->up) {
            undo.push_back({make_action("set_down", action.target,
                                        "恢复 " + action.target + " 为 down")});
        }
        return result;
    }
    if (action.operation == "set_mtu") {
        const InterfaceInfo* target = topology.find(action.target);
        auto result = backend.set_mtu(action.target, action.mtu);
        if (result.ok()) {
            if (target != nullptr && target->mtu != 0) {
                // 快照里的旧值只有在「旧 MTU 合法」时才可回填；0 表示探测没读到。
                LinkAction restore = make_action("set_mtu", action.target,
                                                 "恢复 " + action.target + " 的 MTU 为 " +
                                                     std::to_string(target->mtu));
                restore.mtu = target->mtu;
                undo.push_back({restore});
            } else {
                undo.push_back({make_action(
                    "warn", action.target,
                    "无法撤销 MTU 设置（" + action.target + " 的旧 MTU 未知）")});
            }
        }
        return result;
    }
    if (action.operation == "add_ipv4" && action.address.has_value()) {
        auto result = backend.add_ipv4(action.target, *action.address, action.prefix);
        if (result.ok()) {
            LinkAction restore = make_action("remove_ipv4", action.target,
                                             "移除本次添加的地址 " +
                                                 action.address->to_string());
            restore.address = action.address;
            restore.prefix = action.prefix;
            undo.push_back({restore});
        }
        return result;
    }
    if (action.operation == "remove_ipv4" && action.address.has_value()) {
        auto result = backend.remove_ipv4(action.target, *action.address, action.prefix);
        if (result.ok()) {
            LinkAction restore = make_action("add_ipv4", action.target,
                                             "恢复被移除的地址 " +
                                                 action.address->to_string());
            restore.address = action.address;
            restore.prefix = action.prefix;
            undo.push_back({restore});
        }
        return result;
    }
    return Error{ErrorCode::kInternal, "未知的链路动作: " + action.operation};
}

/// @brief 按逆序执行撤销栈；撤销失败只记警告，不覆盖原始错误。
void rollback(std::vector<UndoStep>& undo, NetBackend& backend,
              std::vector<std::string>& warnings) {
    std::reverse(undo.begin(), undo.end());
    for (const auto& step : undo) {
        const LinkAction& action = step.action;
        if (action.operation == "warn") {
            warnings.push_back("回滚无法完整撤销: " + action.detail);
            continue;
        }
        Result<void> result;
        if (action.operation == "delete_bridge") {
            result = backend.delete_bridge(action.target);
        } else if (action.operation == "clear_slave") {
            result = backend.clear_slave(action.target);
        } else if (action.operation == "set_slave" && action.previous_master.has_value()) {
            // 撤销 set_slave 时目标桥来自探测快照里的原 master。
            result = backend.set_slave(action.target, *action.previous_master);
        } else if (action.operation == "set_down") {
            result = backend.set_down(action.target);
        } else if (action.operation == "set_mtu") {
            result = backend.set_mtu(action.target, action.mtu);
        } else if (action.operation == "add_ipv4" && action.address.has_value()) {
            result = backend.add_ipv4(action.target, *action.address, action.prefix);
        } else if (action.operation == "remove_ipv4" && action.address.has_value()) {
            result = backend.remove_ipv4(action.target, *action.address, action.prefix);
        } else {
            result = Error{ErrorCode::kInternal, "未知的撤销动作: " + action.operation};
        }
        if (!result.ok()) {
            warnings.push_back("回滚失败: " + action.operation + " " + action.target + ": " +
                               result.error().message);
        }
    }
    undo.clear();
}

} // namespace

bool link_ready(const Topology& topology, const std::string& iface, const std::string& bridge,
                std::optional<Ipv4> host_ip, std::uint8_t min_prefix,
                std::optional<std::uint32_t> min_mtu) {
    const InterfaceInfo* port = topology.find(iface);
    const InterfaceInfo* master = topology.find(bridge);
    if (port == nullptr || master == nullptr || port->master != bridge) {
        return false;
    }
    if (!master->up || !master->carrier) {
        return false;
    }
    if (!mtu_satisfies(port, min_mtu) || !mtu_satisfies(master, min_mtu)) {
        return false;
    }
    if (!host_ip.has_value()) {
        // 还不知道设备地址时只确认链路就绪，地址交给后续 plan/ensure 或复用逻辑。
        return true;
    }
    for (const auto& [address, prefix] : master->addresses) {
        if (address.octets == host_ip->octets && prefix >= min_prefix) {
            return true;
        }
    }
    return false;
}

Result<std::vector<LinkAction>> plan_link(const NetIntent& intent, const Topology& topology) {
    if (intent.iface.empty() || intent.bridge.empty()) {
        return Error{ErrorCode::kInvalidArgument, "网络意图缺少 iface 或 bridge"};
    }
    if (intent.iface == intent.bridge) {
        return Error{ErrorCode::kInvalidArgument, "iface 与 bridge 不能相同: " + intent.iface};
    }
    // prefix == 0 会生成 0.0.0.0/0 式主机地址，且 link_ready 的 prefix >= min_prefix 恒真，
    // 让「已就绪」判定在任意地址下都成立——这是 B6-6 的缺陷根源，必须拒绝。
    if (intent.prefix == 0 || intent.prefix > 32) {
        return Error{ErrorCode::kInvalidArgument,
                     "前缀长度必须在 1–32: " + std::to_string(intent.prefix)};
    }
    if (intent.mtu.has_value() && !valid_mtu(*intent.mtu)) {
        return Error{ErrorCode::kInvalidArgument,
                     "MTU 超出 576–65535: " + std::to_string(*intent.mtu)};
    }

    const InterfaceInfo* iface = topology.find(intent.iface);
    if (iface == nullptr) {
        return Error{ErrorCode::kDeviceNotFound, "找不到物理网口: " + intent.iface};
    }
    if (iface->role == LinkRole::kBridge) {
        return Error{ErrorCode::kInvalidArgument, intent.iface + " 是桥设备，不能作为物理口"};
    }
    // 静默抢占会让另一个桥上的设备无声掉线，必须由调用方显式确认。
    if (!iface->master.empty() && iface->master != intent.bridge && !intent.allow_reassign_master) {
        return Error{ErrorCode::kInvalidArgument,
                     "物理口 " + intent.iface + " 已属于桥 " + iface->master + "；确认要把 " +
                         intent.iface + " 从 " + iface->master + " 抢到 " + intent.bridge +
                         " 请传 allow_reassign_master"};
    }

    std::vector<LinkAction> actions;
    const InterfaceInfo* bridge = find_bridge(topology, intent.bridge);
    if (bridge == nullptr) {
        actions.push_back(make_action("ensure_bridge", intent.bridge, "创建桥 " + intent.bridge));
    }
    if (bridge == nullptr || !bridge->up) {
        actions.push_back(make_action("set_up", intent.bridge, "拉起桥 " + intent.bridge));
    }
    if (intent.mtu.has_value()) {
        // 桥 MTU 必须最先设置：ip-link(8) Bridge Caveats 指出 enslave 时新 slave 的 MTU
        // 不得大于桥 MTU（内核返回 ERANGE），所以「桥 → 物理口 → set_slave」是唯一安全顺序。
        const std::uint32_t bridge_mtu = bridge != nullptr ? bridge->mtu : 0;
        if (bridge_mtu != *intent.mtu) {
            actions.push_back(make_action("set_mtu", intent.bridge,
                                          "把 " + intent.bridge + " 的 MTU 设为 " +
                                              std::to_string(*intent.mtu)));
            actions.back().mtu = *intent.mtu;
        }
        if (iface->mtu != *intent.mtu) {
            actions.push_back(make_action("set_mtu", intent.iface,
                                          "把 " + intent.iface + " 的 MTU 设为 " +
                                              std::to_string(*intent.mtu)));
            actions.back().mtu = *intent.mtu;
        }
    }
    if (iface->master != intent.bridge) {
        actions.push_back(make_action("set_slave", intent.iface,
                                      "把 " + intent.iface + " 挂到 " + intent.bridge));
        if (!iface->master.empty()) {
            actions.back().previous_master = iface->master;
        }
    }
    if (intent.host_ip.has_value() && bridge != nullptr) {
        // 同网段的旧地址（换过 IP 的现场）先清掉，避免 SDK 绑错源地址。
        for (const auto& [address, prefix] : bridge->addresses) {
            if (address.to_string() == intent.host_ip->to_string()) {
                continue;
            }
            if (address.same_subnet(*intent.host_ip, intent.prefix)) {
                actions.push_back(make_action("remove_ipv4", intent.bridge,
                                              "移除 " + intent.bridge + " 上的旧地址 " +
                                                  address.to_string() + "/" +
                                                  std::to_string(prefix)));
                actions.back().address = address;
                actions.back().prefix = prefix;
            }
        }
    }
    if (intent.host_ip.has_value() && !has_address(bridge, *intent.host_ip, intent.prefix)) {
        actions.push_back(make_action("add_ipv4", intent.bridge,
                                      "给 " + intent.bridge + " 配置 " +
                                          intent.host_ip->to_string() + "/" +
                                          std::to_string(intent.prefix)));
        actions.back().address = intent.host_ip;
        actions.back().prefix = intent.prefix;
    }
    return actions;
}

Result<LinkReport> ensure_link(const NetIntent& intent, NetBackend& backend, bool dry_run) {
    const auto probe = probe_topology();
    if (!probe.ok()) {
        return probe.error();
    }
    return ensure_link(intent, probe.value(), backend, dry_run);
}

Result<LinkReport> ensure_link(const NetIntent& intent, const Topology& topology,
                               NetBackend& backend, bool dry_run) {
    const auto planned = plan_link(intent, topology);
    if (!planned.ok()) {
        return planned.error();
    }

    LinkReport report;
    report.dry_run = dry_run;
    report.backend = backend.kind();
    report.planned = planned.value();

    const InterfaceInfo* iface = topology.find(intent.iface);
    if (iface != nullptr && !iface->carrier) {
        report.warnings.push_back("物理口 " + intent.iface +
                                  " 当前没有载波（雷达未上电、未插好或线序不对）");
    }
    if (iface != nullptr && iface->role == LinkRole::kWireless) {
        report.warnings.push_back("物理口 " + intent.iface + " 是无线接口，不建议承载雷达");
    }
    if (dry_run) {
        report.ok = true;
        return report;
    }

    std::vector<UndoStep> undo;
    for (const auto& action : report.planned) {
        const auto result = apply_and_record(intent, action, backend, topology, undo);
        if (!result.ok()) {
            if (action.operation == "set_mtu") {
                // 1500 实测能跑（720×540@125 Hz），MTU 失败只降低余量，不阻断自举。
                const InterfaceInfo* target = topology.find(action.target);
                const std::uint32_t actual = target != nullptr ? target->mtu : 0;
                report.warnings.push_back("MTU 设置为 " + std::to_string(action.mtu) + " 失败（" +
                                          action.target + "，实际 " + std::to_string(actual) +
                                          "），GigE 高分辨率下可能丢包: " + result.error().message);
                report.applied.push_back(action);
                continue;
            }
            report.errors.push_back(result.error());
            report.warnings.push_back("执行失败，开始回滚: " + action_detail(intent, action));
            rollback(undo, backend, report.warnings);
            report.ok = false;
            return report;
        }
        report.applied.push_back(action);
    }
    report.ok = true;
    return report;
}
Result<BackendSelection> select_backend(ProcessRunner& runner, Topology& topology,
                                        const NetIntent& intent) {
    BackendSelection selection;
    const auto available = network_manager_available(runner);
    if (!available.ok()) {
        return available.error();
    }
    topology.network_manager_present = available.value();

    const InterfaceInfo* iface = topology.find(intent.iface);
    if (available.value() && iface != nullptr) {
        auto backend = make_network_manager_backend(runner);
        if (backend.ok()) {
            selection.backend = std::move(backend.value());
            return selection;
        }
        selection.warnings.push_back("NetworkManager 后端初始化失败，回退 netlink: " +
                                     backend.error().message);
    } else if (!available.value()) {
        selection.warnings.push_back("未检测到可用的 NetworkManager，使用 netlink 后端");
    }

    auto backend = make_netlink_backend();
    if (!backend.ok()) {
        return backend.error();
    }
    selection.backend = std::move(backend.value());
    return selection;
}

} // namespace diesel::platform::net

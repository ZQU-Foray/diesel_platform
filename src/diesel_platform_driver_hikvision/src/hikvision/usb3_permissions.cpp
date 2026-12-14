#include "hikvision/usb3_permissions.hpp"

#include <array>
#include <cstddef>
#include <utility>

namespace diesel::platform::driver::hikvision::detail {
namespace {

/// @brief 权限位格式化成 4 位八进制（`0660`），与 `ls -l` / udev 规则的写法一致。
std::string octal_mode(std::uint32_t mode) {
    std::array<char, 5> out{};
    out[0] = '0';
    for (std::size_t i = 1; i <= 3; ++i) {
        const unsigned shift = static_cast<unsigned>(3 * (3 - i));
        out[i] = static_cast<char>('0' + ((mode >> shift) & 0x7U));
    }
    // 只取 4 位权限位；`out[4]` 是 `std::array` 的默认值 `'\0'`，带出去会污染文案。
    return std::string(out.data(), 4);
}

/// @brief 当前用户能否直接读写节点：`access()` 结果优先，再按组位推导。
bool is_writable(const Usb3NodePermission& probe) {
    if (probe.user_writable) {
        return true;
    }
    return probe.group_writable && probe.group_is_plugdev && probe.user_in_plugdev;
}

std::string rule_source(std::string_view rule_path) {
    return rule_path.empty() ? std::string(kUsb3UdevRuleName) : std::string(rule_path);
}

std::string rule_basename(std::string_view rule_path) {
    const auto slash = rule_path.find_last_of('/');
    if (slash == std::string_view::npos) {
        return std::string(rule_path);
    }
    return std::string(rule_path.substr(slash + 1));
}

/// @brief `sudo install` 一行：把规则从当前前缀复制到 `/etc/udev/rules.d/`。
std::string install_command(std::string_view rule_path) {
    const std::string source = rule_source(rule_path);
    return "     sudo install -m 644 " + source + " /etc/udev/rules.d/" + rule_basename(source) +
           "\n";
}

/// @brief `udevadm` 一行：重新加载规则并触发，缺这一步已插入的相机不会变权限。
std::string reload_command() {
    return "     sudo udevadm control --reload-rules && sudo udevadm trigger\n";
}

/// @brief 节点名；调用方不知道具体设备时给可读占位，避免拼出「设备节点  不存在」。
std::string node_label(const Usb3NodePermission& probe) {
    return probe.device_node.empty() ? std::string("（未知节点）") : probe.device_node;
}

/// @brief 提示里的一行现状：节点、权限位、属组、用户组成员资格。
std::string describe_state(const Usb3NodePermission& probe) {
    if (!probe.node_exists) {
        return "设备节点 " + node_label(probe) + " 不存在";
    }
    std::string text = "设备节点 " + node_label(probe) + " 权限 " + octal_mode(probe.mode);
    text += probe.group_is_plugdev ? "，属组 plugdev" : "，属组不是 plugdev";
    text += probe.user_in_plugdev ? "，当前用户在 plugdev 组" : "，当前用户不在 plugdev 组";
    text += is_writable(probe) ? "，可写" : "，不可写";
    return text;
}

} // namespace

std::string usb3_rule_install_commands(std::string_view rule_path) {
    return install_command(rule_path) + reload_command();
}

Usb3PermissionReport make_usb3_permission_report(const Usb3NodePermission& probe,
                                                 std::string_view rule_path) {
    Usb3PermissionReport report;
    report.sufficient = probe.node_exists && is_writable(probe);
    report.summary = describe_state(probe);
    if (report.sufficient) {
        return report;
    }

    std::string hint;
    if (!probe.node_exists) {
        hint = "USB3 相机设备节点 " + node_label(probe) +
               " 不存在：先确认相机已插入并上电（lsusb -d 2bdf:0001）；"
               "插好后若仍打不开，按下面两步补齐权限。\n";
    } else {
        hint = "USB3 相机权限不足：" + report.summary + "。按下面两步修复。\n";
    }
    hint += "\n  1) 安装本仓 udev 规则（只放宽到 0660/" + std::string(kUsb3UdevGroup) +
            "，不接管 MVS 已匹配设备）：\n";
    hint += install_command(rule_path);
    hint += "\n  2) 重新加载并触发（缺这一步，已插入的相机不会立刻改变权限）：\n";
    hint += reload_command();
    hint += "\n  装完重新插拔相机后重试。若当前用户仍不在 " + std::string(kUsb3UdevGroup) +
            " 组：sudo usermod -aG " + std::string(kUsb3UdevGroup) +
            " \"$USER\"，重新登录后生效。\n";

    report.fix_hint = std::move(hint);
    return report;
}

} // namespace diesel::platform::driver::hikvision::detail

#include <gtest/gtest.h>

#include <string>

#include "hikvision/usb3_permissions.hpp"

namespace diesel::platform::driver::hikvision::detail {
namespace {

/// @brief 安装前缀里的规则路径（与 `cmake --install` 后的布局一致）。
constexpr char kInstalledRule[] = "/usr/local/share/diesel/udev/99-diesel-usb3vision.rules";
/// @brief 现场设备的 USB 节点路径；只用于断言提示里指到了正确节点。
constexpr char kDeviceNode[] = "/dev/bus/usb/001/004";

Usb3NodePermission make_probe(std::uint32_t mode, bool group_is_plugdev, bool user_in_plugdev) {
    Usb3NodePermission probe;
    probe.device_node = kDeviceNode;
    probe.node_exists = true;
    probe.mode = mode;
    probe.group_is_plugdev = group_is_plugdev;
    probe.group_writable = (mode & 0020U) != 0;
    probe.user_in_plugdev = user_in_plugdev;
    probe.user_writable = false; // 让实现按组位推导，覆盖“组内可写”这条路径
    return probe;
}

/**
 * @brief 情形①：规则已生效，节点 0660/plugdev，用户在 plugdev 组 —— 组内可写。
 *
 * 此时 `access(W_OK)` 可能由组位满足，实现必须据此判为充足且**不**输出修复步骤。
 */
TEST(usb3_permissions, GroupWritableNeedsNoFix) {
    const auto probe = make_probe(0660U, true, true);
    const auto report = make_usb3_permission_report(probe, kInstalledRule);

    EXPECT_TRUE(report.sufficient);
    EXPECT_TRUE(report.fix_hint.empty());
    EXPECT_NE(report.summary.find(kDeviceNode), std::string::npos);
    EXPECT_NE(report.summary.find("0660"), std::string::npos);
    EXPECT_NE(report.summary.find("权限 0660，"), std::string::npos);
    EXPECT_NE(report.summary.find("属组 plugdev"), std::string::npos);
}

/**
 * @brief 情形②：只有 root 可写（0600/root），未装本仓规则 —— 权限不足。
 *
 * 提示必须给出规则文件名与两条命令，操作手可逐条复制执行。
 */
TEST(usb3_permissions, RootOnlyWritableGivesActionableHint) {
    const auto probe = make_probe(0600U, false, false);
    const auto report = make_usb3_permission_report(probe, kInstalledRule);

    EXPECT_FALSE(report.sufficient);
    EXPECT_NE(report.fix_hint.find("99-diesel-usb3vision.rules"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("sudo install -m 644"), std::string::npos);
    EXPECT_NE(report.fix_hint.find(kInstalledRule), std::string::npos);
    EXPECT_NE(report.fix_hint.find("/etc/udev/rules.d/"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("sudo udevadm control --reload-rules"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("sudo udevadm trigger"), std::string::npos);
    // 现状要说清“差在哪”：权限位、节点与组成员资格。
    EXPECT_NE(report.fix_hint.find(kDeviceNode), std::string::npos);
    EXPECT_NE(report.fix_hint.find("0600"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("不在 plugdev 组"), std::string::npos);
    // 权限位必须是干净的 4 位八进制，不能把缓冲区的 '\0' 带进文案。
    EXPECT_EQ(report.summary.find('\0'), std::string::npos);
    EXPECT_NE(report.summary.find("权限 0600，"), std::string::npos);
}

/// @brief 情形③：设备节点不存在（相机没插/已拔出）—— 不足，且先提示查硬件再给命令。
TEST(usb3_permissions, MissingNodeReportsAbsenceAndHint) {
    Usb3NodePermission probe;
    probe.device_node = kDeviceNode;
    probe.node_exists = false;

    const auto report = make_usb3_permission_report(probe, kInstalledRule);

    EXPECT_FALSE(report.sufficient);
    EXPECT_NE(report.summary.find("不存在"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("不存在"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("99-diesel-usb3vision.rules"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("sudo install -m 644"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("sudo udevadm control --reload-rules"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("sudo udevadm trigger"), std::string::npos);
}

/// @brief 命令块单独可用（文档/工具复用）：源路径、目标文件名与两条命令齐全。
TEST(usb3_permissions, InstallCommandsCoverBothSteps) {
    const std::string commands = usb3_rule_install_commands(kInstalledRule);
    EXPECT_NE(commands.find("sudo install -m 644 " + std::string(kInstalledRule)),
              std::string::npos);
    EXPECT_NE(commands.find("/etc/udev/rules.d/99-diesel-usb3vision.rules"), std::string::npos);
    EXPECT_NE(commands.find("sudo udevadm control --reload-rules && sudo udevadm trigger"),
              std::string::npos);
}

} // namespace
} // namespace diesel::platform::driver::hikvision::detail

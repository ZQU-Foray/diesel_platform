#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace diesel::platform::driver::hikvision::detail {

/// @brief 本仓 USB3 Vision udev 规则文件名（`data/udev/` 与安装前缀 `share/diesel/udev/` 同名）。
///
/// 文档、udev 规则与权限提示必须引用同一个名字，避免现场装错文件。
inline constexpr std::string_view kUsb3UdevRuleName = "99-diesel-usb3vision.rules";

/// @brief 规则文件授予的用户组；与 `data/udev/99-diesel-usb3vision.rules` 的 `GROUP=` 一致。
inline constexpr std::string_view kUsb3UdevGroup = "plugdev";

/// @brief 判断「当前用户能否直接打开 USB3 相机」所需的最小信息。
///
/// 全部字段由调用方用 `stat()` / `access(W_OK)` / 组成员查询填好；本模块
/// **不做任何 IO**，因此可在没有相机、没有 udev 的 CI 上单测。
struct Usb3NodePermission {
    /// 设备节点路径，例如 `/dev/bus/usb/001/004`；用于提示里告诉操作手改哪个节点。
    std::string device_node;
    /// `stat(device_node)` 是否成功。节点不存在通常意味着相机没插好。
    bool node_exists = false;
    /// 当前用户对该节点是否有写权限（`access(W_OK)` 的结果）。
    bool user_writable = false;
    /// 当前用户是否属于 `plugdev` 组（`getgroups()` / `getgrouplist()` 的结果）。
    bool user_in_plugdev = false;
    /// 节点属组是否是 `plugdev`（`st_gid` → 组名）。
    bool group_is_plugdev = false;
    /// 组写位（`st_mode & S_IWGRP`）。
    bool group_writable = false;
    /// 权限位（`st_mode & 0777`），只用于提示里打印现状。
    std::uint32_t mode = 0;
};

/// @brief 权限判定结果：现状一句话 + 不足时的可执行修复步骤。
struct Usb3PermissionReport {
    /// 当前用户是否已能直接读写设备节点。
    bool sufficient = false;
    /// 现状描述（节点、权限位、属组、当前用户是否在 plugdev）。
    std::string summary;
    /// 修复步骤：含规则文件名、`sudo install -m 644 …` 与
    /// `sudo udevadm control --reload-rules && sudo udevadm trigger` 两条命令。
    /// `sufficient == true` 时为空。
    std::string fix_hint;
};

/**
 * @brief 按观测快照判定权限是否充足，并生成可执行的修复提示。
 *
 * 判定口径：节点存在，且（当前用户可直接写 **或** 组写位 + 属组 `plugdev` +
 * 用户在 `plugdev` 组）。三者缺一都算不足——避免 `access()` 与 `stat()` 结果
 * 不一致时静默放行。
 *
 * @param probe     设备节点权限观测，见 @ref Usb3NodePermission。
 * @param rule_path 规则文件在磁盘上的位置（源码树 `data/udev/` 或安装前缀
 *                  `share/diesel/udev/`）；提示的 `install` 源路径直接用它。
 * @return 判定结果与提示文案；纯函数，失败不抛异常。
 */
Usb3PermissionReport make_usb3_permission_report(const Usb3NodePermission& probe,
                                                 std::string_view rule_path);

/**
 * @brief 生成安装规则的两条命令（多行文本，含缩进，供提示与文档共用）。
 *
 * 第一条把 @p rule_path 复制到 `/etc/udev/rules.d/99-diesel-usb3vision.rules`，
 * 第二条 `udevadm control --reload-rules` + `udevadm trigger`。@p rule_path 为空时
 * 退化为只看文件名（源码树根目录下执行 `sudo install …` 也能用）。
 */
std::string usb3_rule_install_commands(std::string_view rule_path);

} // namespace diesel::platform::driver::hikvision::detail

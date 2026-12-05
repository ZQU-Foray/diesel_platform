#pragma once

#include <string>

namespace diesel::platform::net::detail {

/// @brief 检查 polkit 授权状态并返回拒绝原因；空字符串表示允许执行（B6-2）。
///
/// 规则与 `apps/diesel_net_helper.cpp` 头注释一致，抽成纯函数以便单测：
/// - 非 root：只有 `dry_run && allow_unprivileged_dry_run` 时允许，否则提示改用 pkexec；
/// - root 但没有 `POLKIT_ACTION_ID == expected_action`（sudo / 直接 root）：拒绝，
///   root 身份不是授权证据；
/// - root、动作 id 匹配，但 `POLKIT_ACTION_UID` 为空或等于 `SUDO_UID`（pkexec 被套在
///   sudo 之下）：授权主体是 root 而不是操作手本人，拒绝；
/// - 其余情况允许。
///
/// @param root             调用者有效 UID 是否为 0（传入而不是在函数内查询，便于测试）
/// @param dry_run          是否只预演
/// @param allow_unprivileged_dry_run 是否显式允许免特权的预演
/// @param action_id        `POLKIT_ACTION_ID` 的值；未设置为空
/// @param expected_action  本 helper 注册的 polkit 动作 id
/// @param action_uid       `POLKIT_ACTION_UID` 的值；未设置为空
/// @param sudo_uid         `SUDO_UID` 的值；未设置为空
/// @return 空字符串表示允许；否则是给用户看的拒绝原因
std::string authorization_problem(bool root, bool dry_run, bool allow_unprivileged_dry_run,
                                  const std::string& action_id, const std::string& expected_action,
                                  const std::string& action_uid, const std::string& sudo_uid);

} // namespace diesel::platform::net::detail

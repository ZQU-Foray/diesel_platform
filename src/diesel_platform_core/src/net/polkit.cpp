#include "net/polkit.hpp"

namespace diesel::platform::net::detail {

std::string authorization_problem(bool root, bool dry_run, bool allow_unprivileged_dry_run,
                                  const std::string& action_id, const std::string& expected_action,
                                  const std::string& action_uid, const std::string& sudo_uid) {
    if (!root) {
        if (dry_run && allow_unprivileged_dry_run) {
            return {};
        }
        return "需要授权：请用 `pkexec diesel-net-helper …` 触发 polkit 授权"
               "（无需改系统时可以加 --dry-run --allow-unprivileged-dry-run）";
    }
    if (action_id != expected_action) {
        return "本程序只接受 polkit 授权调用：root 身份不是授权证据，"
               "请改用 `pkexec diesel-net-helper …`（不要用 sudo 或直接以 root 运行）";
    }
    if (action_uid.empty()) {
        return "polkit 授权信息不完整（缺少授权主体），拒绝执行：请通过 `pkexec` 调用";
    }
    if (!sudo_uid.empty() && sudo_uid == action_uid) {
        // pkexec 之上再套 sudo：授权主体变成了 root 自己，不是操作手本人。
        return "检测到 pkexec 之上还套了一层 sudo：请直接 `pkexec diesel-net-helper …`，"
               "让授权主体是当前登录用户";
    }
    return {};
}

} // namespace diesel::platform::net::detail

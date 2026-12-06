#include <gtest/gtest.h>

#include <string>

#include "net/polkit.hpp"

namespace diesel::platform::net::detail {
namespace {

constexpr const char* kAction = "org.diesel.netconfig.bootstrap";

TEST(PolkitAuthorizationTest, RejectsPlainRootInvocation) {
    // sudo / 直接 root：root 身份本身不是 polkit 授权证据。
    const auto problem = authorization_problem(true, false, false, "", kAction, "", "");
    EXPECT_FALSE(problem.empty());
    EXPECT_NE(problem.find("pkexec"), std::string::npos);
}

TEST(PolkitAuthorizationTest, AcceptsPkexecElevatedCall) {
    EXPECT_EQ(authorization_problem(true, false, false, kAction, kAction, "1000", ""), "");
    EXPECT_EQ(authorization_problem(true, true, false, kAction, kAction, "1000", ""), "");
}

TEST(PolkitAuthorizationTest, RejectsPkexecLaunchedFromSudo) {
    const auto problem = authorization_problem(true, false, false, kAction, kAction, "1000", "1000");
    EXPECT_FALSE(problem.empty());
    EXPECT_NE(problem.find("sudo"), std::string::npos);
}

TEST(PolkitAuthorizationTest, UnprivilegedCallerIsRejectedUnlessDryRunAllowed) {
    EXPECT_FALSE(authorization_problem(false, false, false, "", kAction, "", "").empty());
    EXPECT_FALSE(authorization_problem(false, true, false, "", kAction, "", "").empty());
    EXPECT_EQ(authorization_problem(false, true, true, "", kAction, "", ""), "");
}

TEST(PolkitAuthorizationTest, RejectsForeignActionId) {
    const auto problem = authorization_problem(true, false, false, "org.other.action", kAction,
                                               "1000", "");
    EXPECT_FALSE(problem.empty());
}

TEST(PolkitAuthorizationTest, RejectsMissingActionUid) {
    // 动作 id 对得上但没有授权主体：视为授权信息不完整。
    EXPECT_FALSE(authorization_problem(true, false, false, kAction, kAction, "", "").empty());
}

TEST(PolkitAuthorizationTest, UnprivilegedDryRunNeedsDryRunFlag) {
    // 只给了 --allow-unprivileged-dry-run 没给 --dry-run：仍拒绝，避免借道改系统。
    EXPECT_FALSE(authorization_problem(false, false, true, "", kAction, "", "").empty());
}

} // namespace
} // namespace diesel::platform::net::detail

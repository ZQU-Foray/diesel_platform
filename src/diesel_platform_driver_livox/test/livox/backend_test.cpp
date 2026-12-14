#include <gtest/gtest.h>

#include <filesystem>
#include <memory>

#include "diesel/platform/adapted/config.hpp"
#include "diesel/platform/driver/livox/lidar.hpp"

namespace diesel::platform::driver::livox {
namespace {

adapted::LidarConfig backend_config() {
    adapted::LidarConfig config;
    config.selector.ip_address = "192.168.1.130";
    config.host_ip = "127.0.0.1";
    config.runtime_dir =
        (std::filesystem::temp_directory_path() / "diesel_livox_backend_test").string();
    config.frame_timeout_ms = 50;
    return config;
}

#if DIESEL_DRIVER_LIVOX_HAS_SDK
TEST(BackendTest, PublicFactoryConstructsWithSdk) {
    const adapted::LidarConfig config = backend_config();
    Result<std::unique_ptr<adapted::Lidar>> created = make_lidar(config);
    ASSERT_TRUE(created.ok()) << created.error().message;
    EXPECT_NE(created.value(), nullptr);
    // 不调用 open()：本用例只验证真实后端能构造，避免测试依赖硬件与网络。
    std::filesystem::remove_all(config.runtime_dir);
}
#else
TEST(BackendTest, PublicFactoryReportsSdkUnavailable) {
    const adapted::LidarConfig config = backend_config();
    Result<std::unique_ptr<adapted::Lidar>> created = make_lidar(config);
    ASSERT_TRUE(created.ok()) << created.error().message;

    const Result<void> opened = created.value()->open();
    EXPECT_FALSE(opened.ok());
    EXPECT_EQ(opened.error().code, ErrorCode::kSdkUnavailable);
    std::filesystem::remove_all(config.runtime_dir);
}
#endif

} // namespace
} // namespace diesel::platform::driver::livox

#include "diesel/platform/driver/livox/lidar.hpp"

#include <memory>

#include "livox/lidar_factory.hpp"

namespace diesel::platform::driver::livox {

Result<std::unique_ptr<adapted::Lidar>> make_lidar(const adapted::LidarConfig& config) {
    return detail::make_lidar(config, detail::make_livox_api());
}

} // namespace diesel::platform::driver::livox

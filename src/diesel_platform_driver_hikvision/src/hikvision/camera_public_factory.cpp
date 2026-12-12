#include "diesel/platform/driver/hikvision/camera.hpp"

#include "camera_factory.hpp"

namespace diesel::platform::driver::hikvision {

Result<std::unique_ptr<adapted::Camera>> make_camera(const adapted::CameraConfig& config) {
    return detail::make_camera(config, detail::make_mvs_api());
}

} // namespace diesel::platform::driver::hikvision

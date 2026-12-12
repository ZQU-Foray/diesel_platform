#include "camera_factory.hpp"

#include "camera_impl.hpp"

namespace diesel::platform::driver::hikvision::detail {

Result<std::unique_ptr<adapted::Camera>> make_camera(const adapted::CameraConfig& config,
                                                     std::shared_ptr<MvsApi> api) {
    if (api == nullptr) {
        return Result<std::unique_ptr<adapted::Camera>>(
            make_error(ErrorCode::kInternal, "make_camera() 需要非空的 MvsApi 实现"));
    }
    std::unique_ptr<adapted::Camera> camera = std::make_unique<CameraImpl>(config, std::move(api));
    return Result<std::unique_ptr<adapted::Camera>>(std::move(camera));
}

} // namespace diesel::platform::driver::hikvision::detail

#pragma once

#include <memory>

#include "diesel/platform/adapted/camera.hpp"
#include "diesel/platform/adapted/lidar.hpp"
#include "diesel/platform/exchange/source.hpp"

namespace diesel::platform::exchange {

/**
 * @brief 为相机创建一个进程内直通 `Source`（`exchange_ipc`）。
 *
 * 构造期把 `device` 登记进全局绑定表：同一 `Device` 只能被一个 `Source` 绑定。
 *
 * @param device 已由调用方完成 `open()` / `start()` 的相机；`nullptr` 返回 `kInvalidArgument`。
 * @return 成功时返回独占设备读权限的 `Source<adapted::ImageFrame>`；
 *         - 同一设备已被绑定：`ErrorCode::kInvalidArgument`，
 *           `Error::message` 含 `device already bound`（见 `kDeviceAlreadyBoundMessage`）；
 *         - `device` 为空：`ErrorCode::kInvalidArgument`。
 *
 * @note Source 析构即解绑，同一设备可再次 `make_source()`。
 * @note 返回值只表示「绑定成功」，不改变设备状态。
 */
Result<std::unique_ptr<Source<adapted::ImageFrame>>> make_source(std::shared_ptr<adapted::Camera> device);

/**
 * @brief 为激光雷达创建一个进程内直通 `Source`（`exchange_ipc`）。
 *
 * 契约与相机重载相同；点云与 IMU 共用同一个 `Source`（`Lidar::read()` /
 * `Lidar::read_imu()` 本就由同一个消费者线程交错调用，见 `adapted/lidar.hpp`）。
 *
 * @param device 已由调用方完成 `open()` / `start()` 的雷达；`nullptr` 返回 `kInvalidArgument`。
 * @return 成功时返回独占设备读权限的 `Source<adapted::PointCloudFrame>`；
 *         失败语义同相机重载（`kInvalidArgument` + `device already bound`）。
 */
Result<std::unique_ptr<Source<adapted::PointCloudFrame>>> make_source(
    std::shared_ptr<adapted::Lidar> device);

} // namespace diesel::platform::exchange
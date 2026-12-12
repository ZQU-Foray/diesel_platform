#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "diesel/platform/adapted/config.hpp"
#include "diesel/platform/param/manager.hpp"
#include "diesel/platform/param/schema.hpp"
#include "diesel/platform/param/snapshot.hpp"
#include "diesel/platform/result/result.hpp"

namespace diesel::platform::adapted {

/**
 * @brief Adapted 相机参数的 schema。
 *
 * 供装配根用 `ParamManager` 加载 YAML；字段名与 `CameraConfig` 一一对应。
 * `ParamSpec::hot_reloadable` 的默认值是 `false`：只有能在运行期经
 * `Camera::apply(CameraTuning)` 真正下发的 16 个字段显式置 `true`
 * （见 `docs/camera_config.md` §5.2 与 `decision.md`），其余键热改会被
 * `ParamStore` 以 `kNotHotReloadable` 拒绝，而不是静默接受后永不生效。
 */
param::ParamSchema make_camera_param_schema();

/// @brief Adapted 激光雷达参数的 schema。
param::ParamSchema make_lidar_param_schema();

/**
 * @brief 把已校验的参数快照映射为相机配置。
 *
 * 负责跨字段约束（transport 与 serial/ip、trigger 与 frame_rate、像素格式支持）；
 * 不读取文件、不探测设备能力，失败返回 `ErrorCode::kInvalidArgument`。
 */
Result<CameraConfig> bind_camera_config(const param::ParamSnapshot& snapshot);

/// @brief 把已校验的参数快照映射为激光雷达配置。
Result<LidarConfig> bind_lidar_config(const param::ParamSnapshot& snapshot);

/**
 * @brief 查询一个参数键在相机 schema 里的热改语义。
 *
 * @param schema 相机 schema（通常为 `make_camera_param_schema()`）。
 * @param name   点分参数名，例如 `camera.exposure_us`。
 * @return 未声明返回 `std::nullopt`；否则返回该键是否可热改。
 */
std::optional<bool> tuning_key_spec(const param::ParamSchema& schema, std::string_view name);

/**
 * @brief 把一次热加载变更（`ParamChange` 列表）映射为相机热改指令。
 *
 * 这是「热加载 → `Camera::apply(CameraTuning)`」的唯一入口，驱动侧不需要知道
 * 参数键与 `CameraTuning` 字段的对应关系（键 `camera.x` ↔ 字段 `x`，见
 * `docs/camera_config.md` §5.2）。
 *
 * 语义：
 * - 键不在 schema 中：忽略该键；
 * - 键 `hot_reloadable == false`：返回 `ErrorCode::kInvalidArgument`，整批失败，
 *   调用方不应下发任何部分修改——与 `ParamStore` 拒绝不可热改键一致；
 * - `-1` / `0` 哨兵表示「未设置」：外层 `CameraTuning` 有值、内层 optional 为空
 *   （清除）；否则填新值。
 *
 * 不做跨字段约束（触发模式下帧率必须为 0、自动曝光上下限关系等），
 * 交由驱动在应用时校验。
 */
Result<CameraTuning>
bind_camera_tuning(const param::ParamSchema& schema,
                   const std::vector<param::ParamManager::ParamChange>& changes);

} // namespace diesel::platform::adapted

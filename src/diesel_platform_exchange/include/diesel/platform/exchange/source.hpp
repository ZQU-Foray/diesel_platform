#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <type_traits>

#include "diesel/platform/adapted/device.hpp"
#include "diesel/platform/adapted/frame.hpp"
#include "diesel/platform/adapted/frame_lease.hpp"
#include "diesel/platform/adapted/time_info.hpp"
#include "diesel/platform/result/result.hpp"
#include "diesel/platform/time/duration.hpp"

namespace diesel::platform::exchange {

/**
 * @brief Exchange 层「一帧字节」的读取契约（无 ROS）。
 *
 * `FrameT` 目前只有两种：`ImageFrame`（相机）与 `PointCloudFrame`（雷达）。
 * `adapted::ImuSample` 不是帧，且本层**尚无** IMU 工厂——它是 Adapted 预留的
 * 帧类型，不要据此假设这里存在 IMU 通道。
 *
 * 线程模型（引自 `docs/architecture_layers.md` §3、§6.1）：
 * - 一个 `Source` 独占一个 `Device`，只允许**一个消费者线程**调用 `read()`；
 * - `Source` 与 `Device` 一一对应：自带注册表（`make_source()`）构造的 `Source`
 *   在构造期绑定设备，同一设备上的第二个 `Source` 构造失败；
 * - 不在本类型上暴露 `open/close/recover` 等生命周期方法——设备生命周期不归
 *   Exchange 层管（§2）。
 *
 * 语义：
 * - `read()` 成功时交出设备给出的**同一个** `FrameLease`，不做任何拷贝；
 * - `read()` 失败时原样透传设备的 `Error`（含 `vendor_code`），不重映射错误码；
 * - 时间字段（`stamp` / `receive_stamp` / `device_time_ns` / `sync` /
 *   `device_tick_frequency_hz` / `PointCloudFrame::base_time`）原样透传，不重写。
 */
template <typename FrameT> class Source {
  public:
    // 与 make_source() 的两个重载一一对应；`ImuSample` 没有工厂，不在此列。
    static_assert(std::is_same_v<FrameT, adapted::ImageFrame> ||
                      std::is_same_v<FrameT, adapted::PointCloudFrame>,
                  "Source<FrameT> only supports adapted::ImageFrame / adapted::PointCloudFrame");

    virtual ~Source() = default;

    Source(const Source&) = delete;
    Source& operator=(const Source&) = delete;
    Source(Source&&) = delete;
    Source& operator=(Source&&) = delete;

    /**
     * @brief 读取一帧。
     * @param out 成功时写入帧租约；失败时保持调用前状态。
     * @param timeout 超时；超时返回 `ErrorCode::kTimeout`。
     * @return 成功时 `out` 持有设备给出的同一个租约；失败时原样透传设备错误。
     */
    virtual Result<void> read(adapted::FrameLease<FrameT>& out, time::Duration timeout) = 0;

    /// @brief 本 Source 绑定的设备标识（单一实例的隐含名称，用于诊断日志）。
    ///
    /// 返回值与设备生命周期无关，可在 `Source` 析构后继续持有。
    virtual std::string_view name() const noexcept = 0;

    /**
     * @brief 最近一帧的时钟域自述（契约 §6.3）。
     *
     * 返回类型是 **`adapted::TimeInfo`**：`TimeInfo` / `TimeDomain` / `make_time_info`
     * 属于基底概念，唯一定义于 `adapted/time_info.hpp`；Exchange 层不得另定义同名
     * 结构，也不得用 `using` 别名伪装成自己的类型。
     *
     * 语义（§6.3 四行，实现方必须用 `adapted::make_time_info(sync)` 推导，不得重写映射）：
     * - `stamp_domain`：由最近一帧的 `sync` 逐值映射；`kHostReceive` 单列，不归 `kDevice`；
     * - `receive_stamp_domain`：恒 `kSteady`（`receive_stamp` 永不进 ROS `header`）；
     * - `sync`：原样透传，不推断、不升级；
     * - `stamp_is_absolute_epoch`：仅 `sync ∈ {kPtp, kGpsPps}` 为 true。
     *
     * 未读到任何帧时返回默认值 `{kUnknown, kSteady, kUnknown, false}`：
     * 不抛异常、不阻塞、不等待下一帧。
     */
    virtual adapted::TimeInfo time_info() const = 0;

  protected:
    Source() = default;
};

/// @brief 「同一设备已被绑定」时的固定诊断子串（§6.1）。
///
/// 两个通道（ipc / ros）的 `make_*` 失败时，`Error::message` 都包含它；
/// 消费方按子串断言，改动它等同于改动契约。
inline constexpr std::string_view kDeviceAlreadyBoundMessage = "device already bound";

namespace detail {

/**
 * @brief 把设备登记进进程级绑定表；已被占用时返回 `kInvalidArgument`。
 *
 * 仅供本包的 `make_source()` / `make_ros_source()` 使用：两个通道必须共享同一张表，
 * 否则同一设备可以被 ipc 与 ros 各绑一次，违背「一 Device 一消费者线程」。
 *
 * @param device 设备地址（唯一键）。
 * @param name 设备诊断名（进错误信息）。
 * @param keep_alive 设备强引用，延长到 `unbind_device()` 为止。
 */
Result<void> bind_device(const void* device, std::string name,
                         std::shared_ptr<const void> keep_alive);

/// @brief 解除绑定；未绑定也安全。
void unbind_device(const void* device) noexcept;

/// @brief 设备诊断名：优先序列号，回退 frame_id，最后回退静态类型名。
std::string describe_device(const adapted::Device& device);

} // namespace detail

} // namespace diesel::platform::exchange

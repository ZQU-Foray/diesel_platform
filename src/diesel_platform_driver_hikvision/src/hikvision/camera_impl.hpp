#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diesel/platform/adapted/camera.hpp"
#include "diesel/platform/adapted/config.hpp"
#include "diesel/platform/adapted/frame.hpp"
#include "diesel/platform/adapted/frame_pool.hpp"
#include "diesel/platform/adapted/sensor_info.hpp"
#include "diesel/platform/result/result.hpp"
#include "mvs_api.hpp"
#include "timestamp.hpp"

namespace diesel::platform::driver::hikvision::detail {

/**
 * @brief `adapted::Camera` 的 MVS 实现。
 *
 * 线程模型：
 * - `open/start/stop/close/recover/apply` 由控制线程调用，用 `control_mutex_` 串行化；
 * - 取流线程只由 `start()` 创建，只碰设备句柄与帧池，不持 `control_mutex_`；
 * - `read()` 由单个消费线程调用，只碰帧池；
 * - SDK 异常回调运行在 SDK 线程上，**只**置状态与计数。
 */
class CameraImpl final : public adapted::Camera {
  public:
    CameraImpl(adapted::CameraConfig config, std::shared_ptr<MvsApi> api);

    ~CameraImpl() override;

    CameraImpl(const CameraImpl&) = delete;
    CameraImpl& operator=(const CameraImpl&) = delete;

    Result<void> open() override;

    Result<void> start() override;

    Result<void> stop() override;

    Result<void> close() override;

    Result<void> recover() override;

    adapted::DeviceState state() const noexcept override;

    adapted::SensorInfo info() const override;

    adapted::SensorStats stats() const noexcept override;

    Result<void> read(adapted::FrameLease<adapted::ImageFrame>& out,
                      time::Duration timeout) override;

    Result<void> set_exposure(std::optional<double> microseconds) override;

    Result<void> set_gain(std::optional<double> db) override;

    Result<void> set_frame_rate(std::optional<double> hz) override;

    Result<void> apply(const adapted::CameraTuning& tuning) override;

    Result<void> trigger() override;

    std::vector<std::string> supported_keys() const override;

  private:
    /// @brief SDK 异常回调；运行在 SDK 线程。
    static void on_exception(void* user, std::uint32_t code);

    Result<void> open_locked();

    Result<void> start_locked();

    Result<void> stop_locked();

    Result<void> close_locked();

    Result<void> recover_locked();

    /// @brief `open_locked()` 的设备配置阶段，成功后设备可开始取流。
    Result<void> configure_locked(const DeviceDescriptor& device);

    void release_resources_locked();

    /// @brief 取流线程主体。
    void grab_loop();

    /// @brief 把一帧拷进帧池并发布。
    void publish_frame(const FrameView& frame);

    std::shared_ptr<MvsApi> api_;
    adapted::CameraConfig config_;

    void* handle_ = nullptr;

    std::shared_ptr<adapted::FramePool<adapted::ImageFrame>> pool_;

    std::thread grab_thread_;

    std::atomic<bool> stop_requested_{false};

    std::atomic<adapted::DeviceState> state_{adapted::DeviceState::kClosed};

    /// @brief 串行化控制接口与 `apply()`；取流线程不持有它。
    std::mutex control_mutex_;

    /// @brief 保护 `timestamp_config_` / `frame_id_` / `exposure_us_` 等会被热改的字段。
    std::mutex tuning_mutex_;

    TimestampConfig timestamp_config_;

    std::string frame_id_;

    /// @brief 设备当前曝光/增益的最近一次已知值（µs / dB）。
    ///
    /// `MV_FRAME_OUT_INFO_EX::fExposureTime`/`fGain` 只在开启 chunk 时才有内容，
    /// 默认恒为 0；取流线程用这两个字段兜底，让上层拿到「设备当前配置」而非 0。
    float exposure_hint_us_ = 0.0F;

    float gain_hint_db_ = 0.0F;

    adapted::SensorInfo info_;

    std::atomic<std::uint32_t> consecutive_errors_{0};

    std::atomic<std::uint64_t> frames_received_{0};

    std::atomic<std::uint64_t> frames_delivered_{0};

    std::atomic<std::uint64_t> frames_dropped_{0};

    std::atomic<std::uint64_t> bytes_received_{0};

    std::atomic<std::uint64_t> timeouts_{0};

    std::atomic<std::uint64_t> sdk_errors_{0};

    std::atomic<std::uint64_t> last_sequence_{0};

    std::atomic<std::int32_t> last_vendor_code_{0};

    std::atomic<std::int64_t> last_frame_stamp_ns_{0};

    std::atomic<std::int64_t> last_receive_stamp_ns_{0};

    /// @brief 发布序号与设备帧号；只在取流线程内递增。
    ///
    /// `sequence_` 跨 open()/close()/recover() 单调递增，重连不归零：下游按它去重、
    /// 算端到端时延，序号回退会让新帧被当成旧帧或算出负时延。
    /// 需要「本会话第几帧」请用 `device_frame_number`，需要「第几次 open」请用
    /// `stats().reconnects`。`reconnects` 的定义是「相机被重新打开的累计次数」，
    /// 与是否经由 `recover()` 无关（先 close() 再 open() 也计入）。
    std::uint64_t sequence_ = 0;

    /// @brief 成功 open 的累计次数（含首次）；`stats().reconnects` 由它派生。
    std::uint64_t open_count_ = 0;

    std::uint32_t last_device_frame_number_ = 0;
};

} // namespace diesel::platform::driver::hikvision::detail

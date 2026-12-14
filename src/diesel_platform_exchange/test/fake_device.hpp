#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "diesel/platform/adapted/camera.hpp"
#include "diesel/platform/adapted/frame_pool.hpp"
#include "diesel/platform/adapted/lidar.hpp"

namespace diesel::platform::exchange::test {

/**
 * @brief 测试用相机：实现 Adapted 生命周期与读取契约，不需要 SDK/硬件。
 *
 * 与 core 的 `test/adapted/fake_sensor.hpp` 不同，本夹具只服务 Exchange 层的
 * 出口等价性断言，因此额外提供：
 * - `inject_stamped_frame()`：注入带任意时间字段与模式化载荷的帧，用于逐字段比对；
 * - `payload_size()`：帧池槽位容量，决定可注入的载荷长度；
 * - `fail_next_read()`：让下一次 `read()` 直接返回给定错误（错误透传断言）。
 */
/// 不是 `final`：`source_contract_test.cpp` 用派生类把「设备析构那一刻绑定表是否
/// 仍持有我」写进外部探针，以锁定 Source 成员声明顺序契约（P2-4）。
class FakeCamera : public adapted::Camera {
  public:
    /// @brief 帧池槽位数：2 槽即够「一写一读」，与 core 的 Fake 相机同规模。
    static constexpr std::size_t kSlotCount = 2;
    /// @brief 槽位载荷字节数：Mono8 8x8 图像 64 B，足以承载模式化字节。
    static constexpr std::size_t kPayloadSize = 64;

    FakeCamera()
        : pool_(
              std::make_shared<adapted::FramePool<adapted::ImageFrame>>(kSlotCount, kPayloadSize)) {
        info_.vendor = "fake";
        info_.model = "fake-camera";
        info_.serial = "FAKE-CAM-0001";
        info_.frame_id = "fake_camera";
    }

    Result<void> open() override {
        if (state_ != adapted::DeviceState::kClosed) {
            return fail(ErrorCode::kAlreadyOpen, "camera is already open");
        }
        state_ = adapted::DeviceState::kOpen;
        return Result<void>::success();
    }

    Result<void> start() override {
        if (state_ != adapted::DeviceState::kOpen) {
            return fail(ErrorCode::kNotOpen, "camera is not open");
        }
        state_ = adapted::DeviceState::kStreaming;
        return Result<void>::success();
    }

    Result<void> stop() override {
        if (state_ != adapted::DeviceState::kStreaming) {
            return fail(ErrorCode::kNotOpen, "camera is not streaming");
        }
        state_ = adapted::DeviceState::kOpen;
        return Result<void>::success();
    }

    Result<void> close() override {
        state_ = adapted::DeviceState::kClosed;
        return Result<void>::success();
    }

    Result<void> recover() override {
        if (state_ == adapted::DeviceState::kClosed) {
            return fail(ErrorCode::kNotOpen, "camera is closed");
        }
        state_ = adapted::DeviceState::kOpen;
        return Result<void>::success();
    }

    adapted::DeviceState state() const noexcept override {
        return state_;
    }

    adapted::SensorInfo info() const override {
        return info_;
    }

    adapted::SensorStats stats() const noexcept override {
        return stats_;
    }

    Result<void> read(adapted::FrameLease<adapted::ImageFrame>& out,
                      time::Duration /*timeout*/) override {
        if (state_ != adapted::DeviceState::kStreaming) {
            return fail(ErrorCode::kNotOpen, "camera is not streaming");
        }
        if (next_error_.has_value()) {
            const Error error = *next_error_;
            next_error_.reset();
            return Result<void>::failure(error);
        }
        adapted::FrameLease<adapted::ImageFrame> lease = pool_->try_acquire_latest();
        if (!lease) {
            return fail(ErrorCode::kTimeout, "no frame available");
        }
        ++stats_.frames_delivered;
        out = std::move(lease);
        return Result<void>::success();
    }

    Result<void> set_exposure(std::optional<double> /*microseconds*/) override {
        return Result<void>::success();
    }

    Result<void> set_gain(std::optional<double> /*db*/) override {
        return Result<void>::success();
    }

    Result<void> set_frame_rate(std::optional<double> /*hz*/) override {
        return Result<void>::success();
    }

    // ---- 测试注入接口 ----

    /// @brief 帧池槽位载荷容量（字节）。
    static constexpr std::size_t payload_size() noexcept {
        return kPayloadSize;
    }

    /**
     * @brief 注入一帧：帧元数据取自 `template_frame`，载荷按
     *        `(index * 7 + sequence) & 0xFF` 模式化填充。
     * @return 帧池无空闲槽时为 false（上一帧仍被租约持有）。
     */
    bool inject_stamped_frame(std::uint64_t sequence, const adapted::ImageFrame& template_frame) {
        auto writer = pool_->try_acquire_writer();
        if (!writer.has_value()) {
            return false;
        }
        adapted::ImageFrame& frame = writer->frame();
        frame = template_frame;
        frame.data = writer->data();
        frame.size = writer->payload_size();
        // sequence / frame_id 由夹具按设备信息覆盖：模板帧只描述其余元数据，
        // 避免测试跨帧携带前一次注入的值。
        frame.sequence = sequence;
        frame.frame_id = info_.frame_id;
        for (std::size_t index = 0; index < writer->payload_size(); ++index) {
            writer->data()[index] = static_cast<std::uint8_t>((index * 7U + sequence) & 0xFFU);
        }
        writer->publish();
        ++stats_.frames_received;
        return true;
    }

    /// @brief 让下一次 `read()` 直接返回调用方给定的错误（错误透传断言）。
    void fail_next_read(Error error) {
        next_error_ = std::move(error);
    }

  private:
    static Result<void> fail(ErrorCode code, std::string message) {
        return Result<void>::failure(make_error(code, std::move(message), 0));
    }

    std::shared_ptr<adapted::FramePool<adapted::ImageFrame>> pool_;
    adapted::DeviceState state_ = adapted::DeviceState::kClosed;
    adapted::SensorInfo info_;
    adapted::SensorStats stats_;
    std::optional<Error> next_error_;
};

/**
 * @brief 测试用激光雷达：用于「第二个 Source」与析构解绑、点云地址断言。
 */
/// 同 `FakeCamera`：允许派生以构造析构探针。
class FakeLidar : public adapted::Lidar {
  public:
    static constexpr std::size_t kSlotCount = 2;
    /// @brief 16 个点 × sizeof(PointXYZITL)，够 4 点云注入并留出余量。
    static constexpr std::size_t kPayloadSize = sizeof(adapted::PointXYZITL) * 16;

    FakeLidar()
        : pool_(std::make_shared<adapted::FramePool<adapted::PointCloudFrame>>(kSlotCount,
                                                                               kPayloadSize)) {
        info_.vendor = "fake";
        info_.model = "fake-lidar";
        info_.serial = "FAKE-LIDAR-0001";
        info_.frame_id = "fake_lidar";
    }

    Result<void> open() override {
        state_ = adapted::DeviceState::kOpen;
        return Result<void>::success();
    }

    Result<void> start() override {
        state_ = adapted::DeviceState::kStreaming;
        return Result<void>::success();
    }

    Result<void> stop() override {
        state_ = adapted::DeviceState::kOpen;
        return Result<void>::success();
    }

    Result<void> close() override {
        state_ = adapted::DeviceState::kClosed;
        return Result<void>::success();
    }

    Result<void> recover() override {
        return Result<void>::success();
    }

    adapted::DeviceState state() const noexcept override {
        return state_;
    }

    adapted::SensorInfo info() const override {
        return info_;
    }

    adapted::SensorStats stats() const noexcept override {
        return stats_;
    }

    Result<void> read(adapted::FrameLease<adapted::PointCloudFrame>& out,
                      time::Duration /*timeout*/) override {
        if (state_ != adapted::DeviceState::kStreaming) {
            return Result<void>::failure(make_error(ErrorCode::kNotOpen, "lidar is not streaming"));
        }
        adapted::FrameLease<adapted::PointCloudFrame> lease = pool_->try_acquire_latest();
        if (!lease) {
            return Result<void>::failure(
                make_error(ErrorCode::kTimeout, "no point cloud available"));
        }
        out = std::move(lease);
        return Result<void>::success();
    }

    Result<void> read_imu(adapted::ImuSample& /*out*/, time::Duration /*timeout*/) override {
        return Result<void>::failure(make_error(ErrorCode::kNoData, "no IMU sample available"));
    }

    /// @brief 注入一帧 4 点云。
    bool inject_cloud(std::uint64_t sequence) {
        auto writer = pool_->try_acquire_writer();
        if (!writer.has_value()) {
            return false;
        }
        writer->frame().points = reinterpret_cast<const adapted::PointXYZITL*>(writer->data());
        writer->frame().count = 4;
        writer->frame().sequence = sequence;
        writer->frame().frame_id = info_.frame_id;
        writer->publish();
        return true;
    }

  private:
    std::shared_ptr<adapted::FramePool<adapted::PointCloudFrame>> pool_;
    adapted::DeviceState state_ = adapted::DeviceState::kClosed;
    adapted::SensorInfo info_;
    adapted::SensorStats stats_;
};

} // namespace diesel::platform::exchange::test

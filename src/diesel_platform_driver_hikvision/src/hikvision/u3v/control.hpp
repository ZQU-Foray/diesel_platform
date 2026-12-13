#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "diesel/platform/result/result.hpp"
#include "hikvision/u3v/abrm.hpp"
#include "hikvision/u3v/register_io.hpp"
#include "hikvision/u3v/transport.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief 原生 U3V 控制通道门面：枚举、打开、寄存器读写与 ABRM 访问。
 *
 * 分层职责：
 * - `enumerate()` 只列 U3V 相机并尽力补 ABRM 身份字段（型号/序列号）；权限不足
 *   的设备仍会出现在列表里，`U3vDeviceInfo::open_error` 带原因，现场先看到设备
 *   再处理 udev，而不是被误报为「没有相机」；
 * - `open()` 自己 claim 控制接口 0（由 `LibusbRegisterIo` 持有的通道负责 release），
 *   打开后立即读 ABRM 校验身份；失败返回中文错误；
 * - `read_register()` / `write_register()` 直接转发给 `RegisterIo`，大读自动分片；
 * - `manifest_address()` / `sbrm_address()` 给 S2 manifest 层用。
 *
 * 线程模型：非线程安全，同一实例的调用必须串行（相机控制通道本身也是单事务的）。
 * 生命周期：析构自动关闭；`close()` 可重复调用。
 */
class U3vControl {
  public:
    U3vControl();
    ~U3vControl();

    U3vControl(const U3vControl&) = delete;
    U3vControl& operator=(const U3vControl&) = delete;
    U3vControl(U3vControl&&) noexcept;
    U3vControl& operator=(U3vControl&&) noexcept;

    /**
     * @brief 枚举本机 2bdf:0001 的 U3V 相机。
     *
     * 对能打开的设备读取 ABRM，填充 `model_name` / `serial_number` /
     * `manifest_address` / `sbrm_address` / `response_time_ms` 并置
     * `abrm_readable=true`；打不开或 ABRM 读取失败时保留 bus/address，
     * 把原因写进 `open_error`。没有相机时返回空列表（不是错误）。
     */
    static Result<std::vector<U3vDeviceInfo>> enumerate();

    /**
     * @brief 打开枚举得到的设备。
     *
     * 打开后读 ABRM；身份字段读取失败会关闭通道并返回可读错误。
     * 已打开时返回 `kAlreadyOpen`。
     *
     * @param mode 通道模式：`kControlOnly` 只 claim 控制接口；`kStreaming` 同时 claim
     * 数据/事件接口，取流前必须用后者（数据端点未 claim 时无法读 GVSP）。
     */
    Result<void> open(const U3vDeviceInfo& device, ChannelMode mode = ChannelMode::kControlOnly);

    /// @brief 按序列号打开：同时匹配 ABRM SerialNumber 与 USB iSerialNumber。
    Result<void> open_by_serial(std::string_view serial_number,
                                ChannelMode mode = ChannelMode::kControlOnly);

    /// @brief 按 bus/address 打开；地址会随重新插拔变化，优先用序列号。
    Result<void> open_by_address(std::uint8_t bus_number, std::uint8_t device_address,
                                 ChannelMode mode = ChannelMode::kControlOnly);

    /// @brief 关闭设备；未打开时无操作。
    void close();

    /// @brief 是否已打开。
    bool is_open() const noexcept;

    /// @brief 当前设备信息；未打开时返回最近一次打开/枚举的缓存，字段可能为空。
    const U3vDeviceInfo& device() const noexcept;

    /**
     * @brief 暴露寄存器接缝给上层（S2 manifest / S3 GenICam 节点）。
     * @pre `is_open()` 为真；未打开时返回引用会导致未定义行为，调用方必须先检查。
     */
    RegisterIo& register_io();

    /// @brief 读寄存器；`size` 大于单次事务上限时自动分片。
    Result<std::vector<std::uint8_t>> read_register(std::uint64_t address, std::size_t size);

    /// @brief 写寄存器（指针版本）；大块写在内部切片。
    Result<void> write_register(std::uint64_t address, const std::uint8_t* data, std::size_t size);

    /// @brief 写寄存器（vector 便捷版本）。
    Result<void> write_register(std::uint64_t address, const std::vector<std::uint8_t>& data);

    /// @brief 重新读取整张 ABRM 字段表。
    Result<AbrmFields> read_abrm();

    /// @brief ABRM 声明的 manifest 表地址；未打开或设备未提供时为 0。
    std::uint64_t manifest_address() const noexcept;

    /// @brief ABRM 声明的 SBRM 地址；无 SBRM 时为 0。
    std::uint64_t sbrm_address() const noexcept;

    /// @brief 当前传输统计（命令数/重试/丢弃 ACK/PENDING/wedge 次数）。
    const TransportStats& stats() const noexcept;

    /// @brief 打开时使用的通道模式。
    ChannelMode channel_mode() const noexcept;

    /// @brief 取流数据端点；只 claim 控制接口时返回 `nullptr`。
    StreamEndpoint* stream_endpoint() noexcept;

    /// @brief 通道是否具备取流能力（数据端点已 claim）。
    bool stream_capable() noexcept;

  private:
    Result<void> attach(std::unique_ptr<BulkChannel> channel, U3vDeviceInfo info, ChannelMode mode);

    std::unique_ptr<LibusbRegisterIo> transport_;
    U3vDeviceInfo device_;
    ChannelMode mode_ = ChannelMode::kControlOnly;
};

} // namespace diesel::platform::driver::hikvision::u3v

#pragma once

#include <cstddef>
#include <cstdint>
#include <sys/types.h>
#include <vector>

#include "diesel/platform/link/robolink_frame_parser.hpp"
#include "diesel/platform/link/usb_cdc_port.hpp"

namespace diesel::platform::link {

/**
 * @brief 连接 USB 字节通道与候选帧解析器。
 *
 * 只做「字节 ↔ 完整帧」的搬运：不负责 HELLO 握手，不控制发送频率，也不做执行器使能。
 * 握手、判活与安全闸都在 `RoboLinkHostLink`。
 */
class RoboLinkByteChannel {
  public:
    /**
     * @brief 绑定一个已打开的设备；**不**接管其所有权。
     * @param port 收发所用的 USB CDC 端口，生命周期必须长于本对象。
     */
    explicit RoboLinkByteChannel(UsbCdcPort& port);

    /**
     * @brief 排队发送一帧。
     *
     * 使用独立的帧校验器：上一帧未发完时仍可排队新帧，新帧会接管发送缓冲
     * （旧帧剩余字节被丢弃）。帧必须能拼成完整且合法的候选帧，否则拒绝。
     * 只要解析结果中出现完整帧即视为排队成功——校验器沿用上一帧的残留缓冲，
     * 因此「合法帧的部分前缀」也会被当作一帧收下，排空后由对端丢弃。
     *
     * @param frame 待发送的完整候选帧字节。
     * @return 已排队返回 true；帧非法返回 false（此时发送缓冲保持不变）。
     */
    bool queue_frame(const std::vector<std::uint8_t>& frame);

    /// @return 发送缓冲里是否还有未写出字节。
    bool has_pending_write() const;

    /**
     * @brief 非阻塞发送一次。
     * @return 本次成功写入的字节数；`EAGAIN` 返回 0，其它错误返回 -1。
     */
    ssize_t flush_once();

    /**
     * @brief 非阻塞读取一次。
     * @return 本次拼出的完整帧列表，可能为空；其它读取错误抛 `std::system_error`。
     */
    std::vector<std::vector<std::uint8_t>> receive_once();

    /// 断线后清除旧帧和未发完的数据，避免重连时发送过期控制。
    void reset();

  private:
    UsbCdcPort& port_;
    RoboLinkFrameParser parser_;
    RoboLinkFrameParser tx_verifier_;
    std::vector<std::uint8_t> tx_pending_;
    std::size_t tx_offset_ = 0;
};

} // namespace diesel::platform::link

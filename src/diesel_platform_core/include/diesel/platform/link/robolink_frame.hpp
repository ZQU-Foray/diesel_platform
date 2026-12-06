#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace diesel::platform::link {

/// 零槽保活帧的固定字节数：14 B 帧头 + 0 B 槽位区 + 4 B CRC（见 `src/link/robolink_codec.cpp`
/// 的 `kHeaderSize` / `kCrcSize`）。
inline constexpr std::size_t kKeepaliveFrameBytes = 18;

/**
 * @brief 按候选 RoboLink 帧格式构造零槽保活帧。
 *
 * 「零槽」表示帧内不含任何消息槽位，MCU 只借它维持链路心跳；本函数不发送、不排队，
 * 也不改动任何状态机。帧格式仍是候选稿，**不代表电控固件已支持此格式**。
 *
 * @param seq          帧序号，写入帧头，按小端编码。
 * @param timestamp_us 帧时间戳（微秒），写入帧头，按小端编码。
 * @return 18 字节（`kKeepaliveFrameBytes`）完整帧，含帧头与 CRC。
 */
std::array<std::uint8_t, kKeepaliveFrameBytes> make_keepalive_frame(std::uint16_t seq,
                                                                    std::uint32_t timestamp_us);

} // namespace diesel::platform::link

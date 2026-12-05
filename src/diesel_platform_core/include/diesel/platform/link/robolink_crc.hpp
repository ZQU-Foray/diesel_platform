#pragma once

#include <cstddef>
#include <cstdint>

namespace diesel::platform::link {

/**
 * @brief 计算 CRC-32/ISO-HDLC（反射多项式 0xEDB88320，初值与最终异或均为 0xFFFFFFFF）。
 *
 * 该多项式即网卡/压缩器通用 CRC-32，与组织 `diesel_interfaces` 候选协议帧尾校验一致；
 * 标准校验值见 `test/link/robolink_crc_test.cpp` 的 `StandardCheckValue`。
 *
 * @param data 待校验字节起始地址；`size == 0` 时可以是 nullptr。
 * @param size 待校验字节数。
 * @return 32 位校验值，按小端写入帧尾 4 字节。
 */
std::uint32_t crc32_iso_hdlc(const std::uint8_t* data, std::size_t size);

} // namespace diesel::platform::link

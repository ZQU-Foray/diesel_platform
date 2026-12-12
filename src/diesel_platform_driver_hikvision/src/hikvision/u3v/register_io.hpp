#pragma once

#include <cstdint>
#include <vector>

#include "diesel/platform/result/result.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief USB3 Vision 控制通道的寄存器读写接缝。
 *
 * U3V 的「寄存器」空间是 64 位地址：ABRM（0x0–0x7FF）、SBRM（0x50000 起）、
 * GenICam 节点（0x100000 起）都落在这条地址线上。把「怎么走 USB」与「读写什么语义」
 * 分开，是为了让协议、manifest、GenICam 节点三层都能在不接相机的情况下单测：
 * 测试用内存映射实现本接口即可，生产实现是 `LibusbRegisterIo`。
 *
 * 约定：
 * - `read()` 必须自己把大于单次事务上限的读切成多个 U3VCP READ，调用方只看语义；
 * - 单次 U3VCP READ 的 payload 硬上限见 `transport.hpp` 的常量（实测 2048 B 会把
 *   设备打进 wedge，必须物理拔插），越界由实现返回 `ErrorCode::kInvalidArgument`；
 * - 失败返回的 message 必须是可读中文，带上地址与期望长度，便于现场排查。
 */
class RegisterIo {
  public:
    virtual ~RegisterIo() = default;

    /**
     * @brief 读一段寄存器。
     * @param address 64 位目标地址。
     * @param size 期望字节数，允许 0（返回空向量）。
     * @return 恰好 `size` 字节；失败时带地址与原因。
     */
    virtual Result<std::vector<std::uint8_t>> read(std::uint64_t address,
                                                   std::size_t size) = 0;

    /**
     * @brief 写一段寄存器。
     * @param address 64 位目标地址。
     * @param data 待写字节；实现可按单次事务上限分片，但必须保持顺序。
     */
    virtual Result<void> write(std::uint64_t address,
                               const std::uint8_t* data,
                               std::size_t size) = 0;

    /// 便捷重载：把整段 vector 写出去，子类只需实现指针版本。
    Result<void> write(std::uint64_t address,
                       const std::vector<std::uint8_t>& data) {
        return write(address, data.data(), data.size());
    }
};

} // namespace diesel::platform::driver::hikvision::u3v

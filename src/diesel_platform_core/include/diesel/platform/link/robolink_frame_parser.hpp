#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace diesel::platform::link {

/**
 * @brief 从任意长度的 USB 字节流中提取 CRC 校验通过的完整帧。
 *
 * 内部持有跨调用残留的半个帧，因此同一个实例必须按到达顺序反复 `feed()`；
 * 仅实现候选帧格式，不解读消息槽位，也不代表 MCU 固件已支持此格式。
 */
class RoboLinkFrameParser {
  public:
    /**
     * @brief 追加一段新到达的字节，并取出其中全部完整且 CRC 通过的帧。
     *
     * 垃圾前缀会被跳过；帧头合法但 CRC 不符时丢弃该候选帧并从下一个魔数重新同步；
     * 不足一帧的尾部留到下次调用，不丢弃、不抛异常。
     *
     * @param data 新到达字节的起始地址；`size == 0` 时可以是 nullptr。
     * @param size 本次到达的字节数。
     * @return 本次凑出的完整帧列表，按字节流顺序排列；无完整帧时为空。
     */
    std::vector<std::vector<std::uint8_t>> feed(const std::uint8_t* data, std::size_t size);

  private:
    std::vector<std::uint8_t> pending_;
};

} // namespace diesel::platform::link

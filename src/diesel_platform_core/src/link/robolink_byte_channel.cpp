#include "diesel/platform/link/robolink_byte_channel.hpp"

#include <array>
#include <cerrno>
#include <system_error>

#include "diesel/platform/link/robolink_codec.hpp"

namespace diesel::platform::link {

RoboLinkByteChannel::RoboLinkByteChannel(UsbCdcPort& port) : port_(port) {}

bool RoboLinkByteChannel::queue_frame(const std::vector<std::uint8_t>& frame)
{
    // 先确认是一个完整有效的候选帧，防止把半帧或损坏帧交给设备。
    // 校验器是成员而非局部变量：它在多帧之间保留尾部字节，而「上一帧以单个 0xD3
    // 结尾」是合法尾态——用局部实例会让形如 0xD3 0x91 … 0xD3 的帧被误判为半帧，
    // 表现为队列积压后 flush 提前结束、退避计时漂移。
    const auto parsed = tx_verifier_.feed(frame.data(), frame.size());
    if (parsed.size() != 1 || parsed.front() != frame ||
        !decode_frame(frame).has_value()) {
        return false;
    }
    // 新帧覆盖未写完的旧帧：保留旧帧会把旧序号、旧时间戳混进新序列。
    tx_pending_ = frame;
    tx_offset_ = 0;
    return true;
}

bool RoboLinkByteChannel::has_pending_write() const
{
    return tx_offset_ < tx_pending_.size();
}

ssize_t RoboLinkByteChannel::flush_once()
{
    if (!has_pending_write()) {
        return 0;
    }
    const ssize_t count = port_.write_bytes(
        tx_pending_.data() + tx_offset_, tx_pending_.size() - tx_offset_);
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        return 0;
    }
    if (count > 0) {
        tx_offset_ += static_cast<std::size_t>(count);
        if (!has_pending_write()) {
            tx_pending_.clear();
            tx_offset_ = 0;
        }
    }
    return count;
}

std::vector<std::vector<std::uint8_t>> RoboLinkByteChannel::receive_once()
{
    std::array<std::uint8_t, 512> bytes{};
    const ssize_t count = port_.read_bytes(bytes.data(), bytes.size());
    if (count < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return {};
        }
        throw std::system_error(errno, std::generic_category(), "USB CDC 读取失败");
    }
    if (count == 0) {
        return {};
    }
    auto out = parser_.feed(bytes.data(), static_cast<std::size_t>(count));
    return out;
}

void RoboLinkByteChannel::reset()
{
    parser_ = RoboLinkFrameParser{};
    tx_verifier_ = RoboLinkFrameParser{};
    tx_pending_.clear();
    tx_offset_ = 0;
}

}  // namespace diesel::platform::link

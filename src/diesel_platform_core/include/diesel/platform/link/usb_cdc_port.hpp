#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <sys/types.h>

namespace diesel::platform::link {

/**
 * @brief 一个已打开 USB CDC（`/dev/ttyACM*`）设备的文件描述符所有者。
 *
 * 只负责打开/关闭与原始字节读写；不做行规程、不做协议解析，也不重连——
 * 重连由 `RoboLinkHostLink::step()` 负责。
 */
class UsbCdcPort {
  public:
    /**
     * @brief 记录设备路径但**不**打开设备。
     * @param device_path `/dev/ttyACM*` 等字符设备路径，原样保存。
     */
    explicit UsbCdcPort(std::string device_path);

    /// 文件描述符是独占资源，禁止复制构造（否则两个对象会析构同一个 fd）。
    UsbCdcPort(const UsbCdcPort&) = delete;
    /// 文件描述符是独占资源，禁止复制赋值。
    UsbCdcPort& operator=(const UsbCdcPort&) = delete;

    /**
     * @brief 以非阻塞只读写方式打开设备。
     * @return 成功返回 true；已打开时直接返回 true；打开失败返回 false（不抛异常）。
     */
    bool open();

    /// @return 当前是否持有打开的文件描述符。
    bool is_open() const;

    /// 关闭设备；未打开时为空操作，可重复调用。
    void close();

    /// 析构时若仍持有文件描述符则关闭。
    ~UsbCdcPort();

    /**
     * @brief 非阻塞读一次。
     * @param buffer   接收缓冲。
     * @param capacity `buffer` 可容纳的字节数。
     * @return 实际读取的字节数；无数据可读返回 -1 且 `errno == EAGAIN`，其余错误返回 -1。
     */
    ssize_t read_bytes(std::uint8_t* buffer, std::size_t capacity);

    /**
     * @brief 非阻塞写一次。
     * @param data 待写字节起始地址。
     * @param size 待写字节数。
     * @return 实际写入的字节数（可能小于 `size`）；发送缓冲已满返回 -1 且
     *         `errno == EAGAIN`，其余错误返回 -1。
     */
    ssize_t write_bytes(const std::uint8_t* data, std::size_t size);

  private:
    std::string device_path_; ///< 打开时使用的设备路径。
    int fd_ = -1;             ///< 文件描述符；-1 表示未打开。
};

} // namespace diesel::platform::link

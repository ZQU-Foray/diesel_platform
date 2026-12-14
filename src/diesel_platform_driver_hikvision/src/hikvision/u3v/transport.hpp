#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "diesel/platform/result/result.hpp"
#include "hikvision/u3v/abrm.hpp"
#include "hikvision/u3v/protocol.hpp"
#include "hikvision/u3v/register_io.hpp"
#include "hikvision/u3v/stream.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief libusb 传输层：U3VCP 帧在 bulk 端点上的往返。
 *
 * 设备侧事实（`.dsh-tmp/usb3-probe/REPORT.md` §2/§5，t2 交叉验证）：
 * - USB 标识 2bdf:0001；U3V 接口由 IAD 声明 bFunctionClass=0xEF、bFunctionSubClass=0x05，
 *   落到接口描述符上就是 bInterfaceClass=0xEF、bInterfaceSubClass=0x05；
 * - 控制接口 0，bulk OUT 0x01、bulk IN 0x81，wMaxPacketSize 1024；
 * - 控制事务一次只发一帧 12 B 头 + payload，随后在 IN 端点收 ACK。
 *
 * 为了让协议与门面能在无相机情况下单测，真实 USB 被收在 `BulkChannel` 之后：
 * 生产实现是 transport.cpp 内的 libusb 通道，测试注入脚本化伪通道。
 *
 * 收帧分两段：先收 12 B 固定头，再按头里声明的 payload 长度精确收满（见
 * `receive_frame()`）。ACK 帧长 = 12 + payload，接收缓冲因此按单帧最大 payload
 * （u16 上限 65535 B）开，不存在「缓冲不够、尾部字节滞留端点」的路径。
 *
 * 历史结论更正：本仓早期文档（`usb3-verify` 报告 §5.2、ADR 里的「单次 READ
 * 2048 B 会把设备打进 wedge、需物理拔插」）与真机复核不符。在 MV-CS016-10UC
 * （serial DB2967158，bus 4 addr 7）上实测：
 * - 1500 / 2048 / 2060 B 的单次 READ 全部成功（ACK 帧 1512 / 2060 / 2072 B）；
 * - 请求 ≥ 4096 B 时设备不回应，libusb 报 `LIBUSB_ERROR_IO`，但**链路不 wedged**：
 *   紧随其后的 1024 B 读正常返回；
 * - 单次读的真正边界取决于寄存器窗口（0x60000 的 manifest 表只接受 64 B，
 *   0x100000 的数据区可读 1500/2048 B），不是「设备统一 1500 B 上限」。
 *
 * 因此本层不存在「单次 READ 硬上限」这一设备约束；`kSingleReadLimit` 只是 `read()`
 * 的分片策略值。
 */

/// @brief 海康威视 USB 厂商号。
inline constexpr std::uint16_t kVendorHikvision = 0x2bdf;
/// @brief MV 系列 U3V 相机产品号。
inline constexpr std::uint16_t kProductU3vCamera = 0x0001;
/// @brief U3V 的 IAD 子类号（bFunctionSubClass / bInterfaceSubClass）。
inline constexpr std::uint8_t kU3vInterfaceSubClass = 0x05;
/// @brief U3V 的 IAD 类号（bFunctionClass / bInterfaceClass）。
inline constexpr std::uint8_t kU3vInterfaceClass = 0xef;
/// @brief 控制接口编号（实测相机固定为 0）。
inline constexpr std::uint8_t kControlInterfaceNumber = 0;
/// @brief 控制接口 bulk OUT 端点（实测）。
inline constexpr std::uint8_t kDefaultBulkOutEndpoint = 0x01;
/// @brief 控制接口 bulk IN 端点（实测）。
inline constexpr std::uint8_t kDefaultBulkInEndpoint = 0x81;
/// @brief 数据接口的 bInterfaceProtocol（USB3 Vision：0=控制、1=事件、2=数据）。
inline constexpr std::uint8_t kStreamingInterfaceProtocol = 0x02;
/// @brief 事件接口的 bInterfaceProtocol（本里程碑只 claim，不读取）。
inline constexpr std::uint8_t kEventInterfaceProtocol = 0x01;
/// @brief 数据接口 bulk IN 端点（实测 0x83）。
inline constexpr std::uint8_t kDefaultDataEndpoint = 0x83;

/**
 * @brief 是否需要发 SET_INTERFACE：只有目标 alt 与当前 alt 不同才需要。
 *
 * 真机证据（.dsh-tmp/hil-20261212/probe4.log、probe5.log）：对本来就是 alt 0 的
 * 设备发 `libusb_set_interface_alt_setting(iface, 0)` 会返回 0，但随后该接口的
 * bulk OUT/IN 全部进入 halt，下一次 bulk OUT 必报 LIBUSB_ERROR_IO。打开路径因此
 * 从不调用该请求；本函数把「同 alt 不切换」这条规则留成可单测的表达式。
 */
inline constexpr bool alt_setting_change_required(int current_alt, int target_alt) noexcept {
    return current_alt != target_alt;
}

/// @brief `read()` 的分片大小：单次 U3VCP READ 的 payload 策略上限。
///
/// 这只是**时延策略**而非设备硬约束：MV-CS016-10UC 上 1500/2048/2060 B 均能一次
/// 读回，≥4096 B 设备不回应但链路自行恢复（见类注释的实测记录）。取 1500 让单事务
/// 时延可控、让 manifest/ZIP/XML 的分片读节奏可预测。
inline constexpr std::size_t kSingleReadLimit = 1500;
/// @brief 接收缓冲：12 B 固定头 + 单帧最大 payload（u16 长度字段上限 65535 B）。
///
/// 任何合法 ACK 都能完整装下，因此不会因为缓冲不足而把尾部字节留在端点里。
inline constexpr std::size_t kReceiveBufferSize = kHeaderSize + kMaxPayloadSize;
static_assert(kHeaderSize + kSingleReadLimit <= kReceiveBufferSize,
              "分片上限必须能放进接收缓冲，否则大读必然失步");
/// @brief 单条命令的默认尝试次数；t2 实测 228+145 条命令 0 次重试。
inline constexpr unsigned kDefaultMaxAttempts = 3;
/// @brief 单次事务超时 = ResponseTime × 3 + 100 ms；300 ms → 1 s（t1/t2 实测值）。
inline constexpr std::uint32_t kResponseTimeMultiplier = 3;
/// @brief 超时余量，覆盖设备抖动与 USB 调度。
inline constexpr std::uint32_t kTimeoutMarginMs = 100;
/// @brief 超时下限，避免设备声明过小导致事务被误判。
inline constexpr std::uint32_t kMinTransactionTimeoutMs = 500;
/// @brief 超时上限，避免设备异常时单条命令挂太久。
inline constexpr std::uint32_t kMaxTransactionTimeoutMs = 2000;
/// @brief 单次尝试内最多连续处理多少个 PENDING_ACK / 过期 ACK，防止死循环。
inline constexpr unsigned kMaxPendingPerAttempt = 8;
/// @brief 单帧最多允许多少次 bulk IN 分片，防止异常设备用极小分片拖死收帧循环。
inline constexpr unsigned kMaxFrameTransfers = 1024;

/// @brief 由 ABRM 的 MaxDeviceResponseTime 推导单次事务超时（毫秒）。
std::uint32_t transaction_timeout_ms(std::uint32_t response_time_ms) noexcept;

/**
 * @brief 批量端点抽象：只负责在给定端点上收发原始字节。
 *
 * 生产实现封装 libusb（claim 接口 0 / alt 0 / 1 s 超时）；测试实现按脚本回放
 * ACK、PENDING、超时与 id 错配。`send` 与 `receive` 的方向必须固定，
 * `LibusbRegisterIo` 会拒绝反向端点。
 */
class BulkChannel {
  public:
    virtual ~BulkChannel() = default;

    /// @brief bulk OUT 端点地址（bit7 必须为 0，如 0x01）。
    virtual std::uint8_t out_endpoint() const noexcept = 0;
    /// @brief bulk IN 端点地址（bit7 必须为 1，如 0x81）。
    virtual std::uint8_t in_endpoint() const noexcept = 0;

    /**
     * @brief 在 OUT 端点发一帧。
     * @return 超时返回 `kTimeout`，设备拔出返回 `kDisconnected`，接口被占返回 `kBusy`。
     */
    virtual Result<void> send(const std::uint8_t* data, std::size_t size,
                              std::uint32_t timeout_ms) = 0;

    /**
     * @brief 在 IN 端点收一帧。
     * @param buffer 接收缓冲。
     * @param capacity 缓冲容量。
     * @return 实收字节数；超时返回 `kTimeout`。
     */
    virtual Result<std::size_t> receive(std::uint8_t* buffer, std::size_t capacity,
                                        std::uint32_t timeout_ms) = 0;

    /**
     * @brief 取流用的数据端点；只在以 `ChannelMode::kStreaming` 打开时非空。
     *
     * 默认返回 `nullptr`：只 claim 控制接口的通道不支持取流，`start_grabbing()`
     * 据此给出明确错误，而不是在数据端点未 claim 的情况下盲读。
     */
    virtual StreamEndpoint* stream_endpoint() noexcept {
        return nullptr;
    }
};

/**
 * @brief 打开通道时 claim 哪些 U3V 接口。
 *
 * - `kControlOnly`：只 claim 控制接口（枚举 / GenICam 节点读写）；
 * - `kStreaming`：额外 claim 数据接口（bInterfaceProtocol=0x02，bulk IN 0x83）与
 *   事件接口（bInterfaceProtocol=0x01，bulk IN 0x82）。取流必须 claim 数据接口并
 *   对全部 bulk 端点 `clear_halt`，否则第一次 bulk IN 就停摆（真机 spike 结论）。
 */
enum class ChannelMode {
    kControlOnly,
    kStreaming,
};

/// @brief 传输层可调参数；默认值即实测标定值。
struct TransportOptions {
    /// @brief 单条命令最大尝试次数（含首次）。
    unsigned max_attempts = kDefaultMaxAttempts;
    /// @brief 首条请求 id；每条命令递增，1..0xfffe 循环。
    std::uint16_t first_request_id = kFirstRequestId;
    /// @brief 设备最大响应时间，决定单次事务超时。
    std::uint32_t response_time_ms = kDefaultResponseTimeMs;
};

/// @brief 传输统计；用于现场诊断与单测断言。
struct TransportStats {
    /// @brief 实际发出的 U3VCP 命令帧数（含重试）。
    std::uint64_t commands_sent = 0;
    /// @brief 因超时/坏帧/过期 ACK 而重发的次数。
    std::uint64_t retries = 0;
    /// @brief 因 id 不匹配被丢弃的 ACK 数。
    std::uint64_t discarded_acks = 0;
    /// @brief 收到 PENDING_ACK 的次数。
    std::uint64_t pending_acks = 0;
    /// @brief 连续超时判定 wedge 的次数。
    std::uint64_t wedges = 0;
};

/**
 * @brief `RegisterIo` 的 libusb 实现：组帧、收发、ACK 校验与分片。
 *
 * 生命周期：`create()` 成功即拥有通道；析构时释放通道（libusb 实现会 release
 * 接口并关闭设备）。同一时刻只允许一个线程调用；上层 `U3vControl` 负责串行化。
 */
class LibusbRegisterIo final : public RegisterIo {
  public:
    /**
     * @brief 构造并校验端点方向。
     *
     * 反向端点（OUT 端点带 bit7，或 IN 端点不带 bit7）、空通道、相同端点都会
     * 返回 `kInvalidArgument`，避免把 ACK 写到 IN 端点后静默失败。
     *
     * @param channel 批量端点通道，所有权转入。
     * @param options 重试/超时/请求 id 参数。
     */
    static Result<std::unique_ptr<LibusbRegisterIo>> create(std::unique_ptr<BulkChannel> channel,
                                                            TransportOptions options = {});

    ~LibusbRegisterIo() override;

    LibusbRegisterIo(const LibusbRegisterIo&) = delete;
    LibusbRegisterIo& operator=(const LibusbRegisterIo&) = delete;

    /**
     * @brief 读一段寄存器；大于 `kSingleReadLimit` 时自动切成多个事务。
     *
     * 分片偏移始终相对 `address`，每片按 4 B 对齐（设备对未对齐 READ 回 0x8005）。
     * `size == 0` 返回空向量；任一分片失败即返回带分片序号与地址的错误。
     */
    Result<std::vector<std::uint8_t>> read(std::uint64_t address, std::size_t size) override;

    /// @brief 写一段寄存器；大于上限时按 4 B 对齐切片，顺序发送。
    Result<void> write(std::uint64_t address, const std::uint8_t* data, std::size_t size) override;

    /**
     * @brief 单次事务读（不分片），供 golden 交互、诊断与 HIL 复测使用。
     *
     * 单事务能承载的 payload 上限由 U3VCP 头的 u16 长度字段决定（65535 B）；
     * 生产路径请走 `read()`——它按 `kSingleReadLimit` 分片，单事务时延更可控。
     */
    Result<std::vector<std::uint8_t>> read_once(std::uint64_t address, std::uint16_t size);

    /// @brief 单次事务写（不分片）；`size` 必须 ≤ 0xffff - 8。
    Result<void> write_once(std::uint64_t address, const std::uint8_t* data, std::size_t size);

    /// @brief 传输统计快照。
    const TransportStats& stats() const noexcept;

    /**
     * @brief 底层批量通道上的取流数据端点。
     *
     * 返回 `nullptr` 表示这条通道只 claim 了控制接口（`ChannelMode::kControlOnly`），
     * 取流前必须用 `ChannelMode::kStreaming` 重新打开设备。
     */
    StreamEndpoint* stream_endpoint() noexcept;

    /// @brief 当前配置。
    const TransportOptions& options() const noexcept;

    /// @brief 下一次将使用的请求 id（测试回绕用）。
    std::uint16_t current_request_id() const noexcept;

  private:
    LibusbRegisterIo(std::unique_ptr<BulkChannel> channel, TransportOptions options);

    /// 发请求并等待匹配 ACK；内部处理 PENDING、过期 ACK、超时重试与 wedge 判定。
    Result<Frame> transact(Command expected_ack, std::vector<std::uint8_t> request,
                           std::uint16_t request_id, std::string_view context);

    /**
     * @brief 从 IN 端点收一帧：先收满 12 B 固定头，再按头里的 payload 长度收满。
     *
     * 收帧长度完全由帧头决定，因此不存在「缓冲不够、尾部字节滞留在端点」的路径；
     * 缓冲必须至少 `kHeaderSize + 头里声明的 payload`。
     *
     * @param buffer 接收缓冲（至少 `kHeaderSize` 字节）。
     * @param timeout_ms 单次 bulk IN 的超时。
     * @param progress 出参：本轮已收到的字节数，供调用方判断链路是否还活着。
     * @return 整帧字节数（`kHeaderSize + payload`）；坏帧/超长帧/超时按对应错误码返回。
     */
    Result<std::size_t> receive_frame(std::vector<std::uint8_t>& buffer, std::uint32_t timeout_ms,
                                      std::size_t& progress);

    std::unique_ptr<BulkChannel> channel_;
    TransportOptions options_;
    TransportStats stats_;
    WedgeDetector wedge_;
    std::uint16_t request_id_;
};

/// @brief USB 层设备信息；ABRM 身份字段由 `U3vControl::enumerate()` 补充。
struct U3vDeviceInfo {
    /// @brief USB 总线号。
    std::uint8_t bus_number = 0;
    /// @brief USB 设备地址（同一总线内唯一）。
    std::uint8_t device_address = 0;
    std::uint16_t vendor_id = 0;
    std::uint16_t product_id = 0;
    /// @brief USB iSerialNumber 字符串；可能与 ABRM SerialNumber 不同。
    std::string usb_serial_number;
    /// @brief iManufacturer 字符串。
    std::string manufacturer;
    /// @brief iProduct 字符串。
    std::string product;
    /// @brief 控制接口编号（实测 0）。
    std::uint8_t control_interface = kControlInterfaceNumber;
    /// @brief 控制 bulk OUT 端点。
    std::uint8_t out_endpoint = kDefaultBulkOutEndpoint;
    /// @brief 控制 bulk IN 端点。
    std::uint8_t in_endpoint = kDefaultBulkInEndpoint;
    /// @brief ABRM ModelName；读不到时为空。
    std::string model_name;
    /// @brief ABRM SerialNumber；读不到时为空。
    std::string serial_number;
    /// @brief ABRM 声明的最大响应时间（毫秒）。
    std::uint32_t response_time_ms = kDefaultResponseTimeMs;
    /// @brief ABRM manifest 表地址。
    std::uint64_t manifest_address = 0;
    /// @brief ABRM 声明的 SBRM 地址。
    std::uint64_t sbrm_address = 0;
    /// @brief 是否成功读到 ABRM 身份字段。
    bool abrm_readable = false;
    /// @brief 打开/读 ABRM 失败的可读原因；成功时为空。
    std::string open_error;
    /**
     * @brief 打开失败的原始错误码（`kOk` 表示可打开）。
     *
     * 必须保留 libusb 的真实归类（`kPermissionDenied` / `kBusy` / `kDisconnected`），
     * 上层据此决定是否补 udev 提示：BUSY 是占用不是权限，不能误报成 udev 问题。
     */
    ErrorCode open_error_code = ErrorCode::kOk;

    /// @brief 用于日志的一行描述：bus/address、型号、序列号。
    std::string describe() const;
};

/**
 * @brief 枚举 2bdf:0001 的 U3V 相机（USB 层信息，不读 ABRM）。
 *
 * 只返回带 U3V 控制接口（bInterfaceClass=0xEF、bInterfaceSubClass=0x05）的设备；
 * 打不开设备（udev 权限不足 / 被占用）时仍返回条目，`open_error` 里带可读原因，
 * 由上层决定是否让 `open()` 报错。
 */
Result<std::vector<U3vDeviceInfo>> enumerate_libusb_devices();

/**
 * @brief 按 bus/address 打开设备并返回可收发 U3VCP 帧的批量通道（只 claim 控制接口）。
 *
 * 等价于 `open_libusb_channel(bus, address, ChannelMode::kControlOnly)`。
 */
Result<std::unique_ptr<BulkChannel>> open_libusb_channel(std::uint8_t bus_number,
                                                         std::uint8_t device_address);

/**
 * @brief 按 bus/address 打开设备并返回批量通道，可同时 claim 取流接口。
 *
 * 内部完成 libusb_open、claim 控制/数据/事件接口、端点发现与全部 bulk 端点
 * `clear_halt`；失败时把 libusb 错误映射为平台错误码（权限、忙、未找到、断开等），
 * 并附 `libusb_error_name` 原文。`kStreaming` 模式下若设备没有声明数据接口，返回
 * `kNotSupported`：没有数据端点就不可能取流，不能假装成功。
 */
Result<std::unique_ptr<BulkChannel>>
open_libusb_channel(std::uint8_t bus_number, std::uint8_t device_address, ChannelMode mode);

} // namespace diesel::platform::driver::hikvision::u3v

#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "diesel/platform/result/result.hpp"
#include "hikvision/u3v/register_io.hpp"

namespace diesel::platform::driver::hikvision::u3v {

/**
 * @brief USB3 Vision 取流（S4）：SIRM 协商、UVSP 帧解析与帧组装。
 *
 * 本文件只做协议，不碰 libusb：控制面走 `RegisterIo`（GenCP），数据面走
 * `StreamEndpoint`（bulk IN）。因此整条取流路径都能用伪寄存器 + 伪端点离线单测。
 *
 * 协议事实来自真机 spike（`.dsh-tmp/s4/grab3.cpp`，MV-CS016-10UC / DB2967158，
 * 连续 20/20 帧通过）与 USB3 Vision 1.0.1 规范第 7、10 章；Aravis 源码只作协议
 * 交叉参考（LGPL，未复制任何代码）：
 * - 控制接口 0（bulk OUT 0x01 / IN 0x81），数据接口 2（bulk IN 0x83），事件接口 1
 *   （bulk IN 0x82，本里程碑不接）；
 * - 起流顺序：读 SBRM → SBRM+0x20 得 SIRM → `AcquisitionStop=1` → `AcquisitionStart=1`
 *   → 写 SI 参数 → `control=1` → 读数据端点。顺序颠倒会 `LIBUSB_ERROR_TIMEOUT`。
 */

/// @brief ABRM 内声明 SBRM 地址的字段（USB3 Vision 1.0.1 §7.2.9；真机实测 0x1d8）。
inline constexpr std::uint64_t kAbrmSbrmAddressOffset = 0x1d8;
/// @brief SBRM 内声明 SIRM 地址的字段（USB3 Vision 1.0.1 §7.3；Aravis 同名常量）。
inline constexpr std::uint64_t kSbrmSirmAddressOffset = 0x20;

/// @brief SIRM `Info`：bit31..24 是 SI 对齐位（值为 log2(alignment)）。
inline constexpr std::uint64_t kSirmInfoOffset = 0x00;
/// @brief SIRM `Control`：bit0=1 打开数据流。
inline constexpr std::uint64_t kSirmControlOffset = 0x04;
/// @brief SIRM `RequiredPayloadSize`（u64）：设备要求的整帧载荷字节数。
inline constexpr std::uint64_t kSirmRequiredPayloadSizeOffset = 0x08;
/// @brief SIRM `RequiredLeaderSize`（u32）：设备要求的 leader 字节数。
inline constexpr std::uint64_t kSirmRequiredLeaderSizeOffset = 0x10;
/// @brief SIRM `RequiredTrailerSize`（u32）：设备要求的 trailer 字节数。
inline constexpr std::uint64_t kSirmRequiredTrailerSizeOffset = 0x14;
/// @brief SIRM `MaxLeaderSize`（u32）：主机接受的 leader 上限。
inline constexpr std::uint64_t kSirmMaxLeaderSizeOffset = 0x18;
/// @brief SIRM `PayloadSize`（u32）：单次 bulk 传输的数据字节数。
inline constexpr std::uint64_t kSirmPayloadSizeOffset = 0x1c;
/// @brief SIRM `PayloadCount`（u32）：整帧载荷被切成的块数。
inline constexpr std::uint64_t kSirmPayloadCountOffset = 0x20;
/// @brief SIRM `Transfer1Size`（u32）：最后一块的字节数。
inline constexpr std::uint64_t kSirmTransfer1SizeOffset = 0x24;
/// @brief SIRM `Transfer2Size`（u32）：第二块余量（本机为 0）。
inline constexpr std::uint64_t kSirmTransfer2SizeOffset = 0x28;
/// @brief SIRM `MaxTrailerSize`（u32）：主机接受的 trailer 上限。
inline constexpr std::uint64_t kSirmMaxTrailerSizeOffset = 0x2c;

/// @brief `Control` 寄存器的「打开数据流」位。
inline constexpr std::uint32_t kSirmControlStreamEnable = 0x1;
/// @brief `Info` 里对齐位的掩码与移位（值为 log2(alignment)）。
inline constexpr std::uint32_t kSirmInfoAlignmentMask = 0xff000000;
inline constexpr std::uint32_t kSirmInfoAlignmentShift = 24;

/// @brief `AcquisitionStart` 命令寄存器（真机 GenICam XML 里同名命令节点的地址）。
inline constexpr std::uint64_t kAcquisitionStartRegister = 0x00030804;
/// @brief `AcquisitionStop` 命令寄存器（同上）。
inline constexpr std::uint64_t kAcquisitionStopRegister = 0x00030808;

/// @brief UVSP leader 包头 magic：小端读出 `0x4C563355`，ASCII "U3VL"。
inline constexpr std::uint32_t kUvspLeaderMagic = 0x4c563355;
/// @brief UVSP trailer 包头 magic：小端读出 `0x54563355`，ASCII "U3VT"。
inline constexpr std::uint32_t kUvspTrailerMagic = 0x54563355;
/// @brief 所有 UVSP 包共用的 16 B 包头长度。
inline constexpr std::size_t kUvspHeaderSize = 16;
/// @brief leader 总长（真机实测 52 B，与 SIRM `RequiredLeaderSize` 一致）。
inline constexpr std::size_t kUvspLeaderSize = 52;
/// @brief trailer 总长（真机实测 32 B，与 SIRM `RequiredTrailerSize` 一致）。
inline constexpr std::size_t kUvspTrailerSize = 32;
/// @brief leader 的 payload type：图像帧。
inline constexpr std::uint16_t kUvspPayloadTypeImage = 0x0001;
/// @brief PFNC 码 `Mono8`（GenICam PFNC 1.1：0x01080001，8 bit / 单通道）。
inline constexpr std::uint32_t kUvspPixelFormatMono8 = 0x01080001;
/// @brief PFNC 码 `BayerGR8`（GenICam PFNC 1.1：0x01080008）。
inline constexpr std::uint32_t kUvspPixelFormatBayerGr8 = 0x01080008;
/// @brief PFNC 码 `BayerRG8`（GenICam PFNC 1.1：0x01080009）；本机 MV-CS016-10UC 的实测默认格式。
inline constexpr std::uint32_t kUvspPixelFormatBayerRg8 = 0x01080009;
/// @brief PFNC 码 `BayerGB8`（GenICam PFNC 1.1：0x0108000A）。
inline constexpr std::uint32_t kUvspPixelFormatBayerGb8 = 0x0108000A;
/// @brief PFNC 码 `BayerBG8`（GenICam PFNC 1.1：0x0108000B）。
inline constexpr std::uint32_t kUvspPixelFormatBayerBg8 = 0x0108000B;

/**
 * @brief 主机单次 bulk IN 的上限字节数。
 *
 * 真机证据（`.dsh-tmp/s4/grab3.cpp` 与 Aravis `arvuvstream.c` 的默认值）：
 * - 设备按 SI 协商的 `PayloadSize` 一块一块发，16 KiB 是设备侧默认分块，写更大值
 *   或要求整帧单包会直接超时收不到数据；
 * - 本机协商结果就是 16384（94 块 + 末块 15104），因此这里取 16384 作为默认值。
 */
inline constexpr std::uint32_t kDefaultMaximumTransferSize = 16384;

/// @brief 一帧的 UVSP trailer 解析结果。
struct UvspTrailer {
    /// @brief trailer 声明的整帧载荷字节数，用于与 SIRM 协商值互相校验。
    std::uint64_t payload_size = 0;
};

/// @brief 一帧的 UVSP leader 解析结果（字段已按小端解出）。
struct UvspLeader {
    /// @brief 16 B 包头里的尺寸字段，仅用于诊断（不同固件含义有分歧）。
    std::uint16_t header_size = 0;
    /// @brief 设备帧号，每帧 +1；映射到 `ImageFrame::device_frame_number`。
    std::uint64_t frame_id = 0;
    /// @brief payload 类型；图像帧为 `kUvspPayloadTypeImage`。
    std::uint16_t payload_type = 0;
    /// @brief 设备时间戳（纳秒，USB3 Vision SI 定义）。
    std::uint64_t timestamp = 0;
    /// @brief PFNC 像素格式码；Mono8 = `kUvspPixelFormatMono8`、BayerRG8 =
    /// `kUvspPixelFormatBayerRg8`（本机实测值）。
    std::uint32_t pixel_format = 0;
    /// @brief 图像宽（像素）。
    std::uint32_t width = 0;
    /// @brief 图像高（像素）。
    std::uint32_t height = 0;
    /// @brief ROI 左上角 x 偏移（像素）。
    std::uint32_t offset_x = 0;
    /// @brief ROI 左上角 y 偏移（像素）。
    std::uint32_t offset_y = 0;
};

/**
 * @brief SI（Stream Information）协商结果：要写回 SIRM 的六个参数。
 *
 * 字段与 SIRM 偏移一一对应；真机协商值：payload_size=16384、payload_count=94、
 * transfer1=15104、transfer2=0、max_leader=52、max_trailer=32。
 */
struct SiParameters {
    /// @brief SI 对齐粒度（字节），来自 SIRM `Info` 的高 8 位。
    std::uint32_t alignment = 1;
    /// @brief 单块载荷字节数（SIRM+0x1c）。
    std::uint32_t payload_size = 0;
    /// @brief 整帧载荷块数（SIRM+0x20）。
    std::uint32_t payload_count = 0;
    /// @brief 末块字节数（SIRM+0x24）。
    std::uint32_t transfer1_size = 0;
    /// @brief 第二余量（SIRM+0x28），本机为 0。
    std::uint32_t transfer2_size = 0;
    /// @brief leader 上限（SIRM+0x18）。
    std::uint32_t max_leader_size = 0;
    /// @brief trailer 上限（SIRM+0x2c）。
    std::uint32_t max_trailer_size = 0;

    /// @brief 协商后一帧图像应有的载荷字节数。
    std::uint64_t payload_bytes() const noexcept {
        return static_cast<std::uint64_t>(payload_size) * payload_count + transfer1_size +
               transfer2_size;
    }
};

/**
 * @brief 由设备上报的请求值与主机上限算出要写回的 SI 参数。
 *
 * 计算规则与 USB3 Vision 规范一致（Aravis `arv_uv_stream_set_info()` 是同一套）：
 * - `alignment = 1 << ((info & 0xff000000) >> 24)`；
 * - 主机上限先按对齐向下取整，得到单块最大字节数；
 * - `payload_size = min(设备要求, 对齐后的上限)`；
 * - `payload_count = 设备要求 / payload_size`（向下取整）；
 * - `transfer1_size = align(设备要求 % payload_size)`，`transfer2_size = 0`；
 * - leader/trailer 取设备要求值并按对齐向上补齐；设备写 0 表示未声明，按 UVSP 固定
 *   长度（52 B / 32 B）写回；声明成别的长度说明固件不兼容，直接返回 `kNotSupported`。
 *
 * 设备要求值必须恰好被这几块覆盖，否则返回 `kInvalidArgument`：宁可报错，也不要
 * 写一组设备收不下、读侧又对不齐的参数。
 *
 * @param info SIRM `Info` 寄存器原值。
 * @param required_payload_size SIRM `RequiredPayloadSize`（整帧载荷字节数）。
 * @param required_leader_size SIRM `RequiredLeaderSize`。
 * @param required_trailer_size SIRM `RequiredTrailerSize`。
 * @param maximum_transfer_size 主机单次 bulk IN 上限（默认 16 KiB）。
 */
Result<SiParameters> compute_si_parameters(std::uint32_t info, std::uint64_t required_payload_size,
                                           std::uint32_t required_leader_size,
                                           std::uint32_t required_trailer_size,
                                           std::uint32_t maximum_transfer_size);

/**
 * @brief 解析 UVSP leader（52 B）。
 *
 * 校验 magic 与长度；`header_size` 只做诊断记录——真机该字段等于包总长，但规范没有
 * 强制它包含 16 B 包头，因此不把它作为判据（magic + 精确长度已足以定帧）。
 *
 * @param data leader 字节。
 * @param size 实际可读字节数，必须等于 `kUvspLeaderSize`。
 */
Result<UvspLeader> parse_uvsp_leader(const std::uint8_t* data, std::size_t size);

/**
 * @brief 解析 UVSP trailer（32 B）。
 * @param data trailer 字节。
 * @param size 实际可读字节数，必须等于 `kUvspTrailerSize`。
 */
Result<UvspTrailer> parse_uvsp_trailer(const std::uint8_t* data, std::size_t size);

/**
 * @brief 取流数据面：bulk IN 收字节与端点 halt 清理。
 *
 * 生产实现是 libusb 通道（`transport.cpp`），测试注入脚本化伪端点；两端都必须
 * 遵守「超时返回 `kTimeout` 且不消费任何字节」的约定。
 */
class StreamEndpoint {
  public:
    virtual ~StreamEndpoint() = default;

    /// @brief 数据 bulk IN 端点地址（bit7 为 1，如 0x83）。
    virtual std::uint8_t data_endpoint() const noexcept = 0;

    /**
     * @brief 从数据端点收一段字节。
     *
     * @param buffer 接收缓冲。
     * @param capacity 缓冲容量；调用方按 SI 协商的单块大小传，读侧不跨块拼接。
     * @param timeout_ms 本次传输超时。
     * @return 实收字节数；超时返回 `kTimeout`（此时端点里不会残留本次请求的字节）。
     */
    virtual Result<std::size_t> receive_data(std::uint8_t* buffer, std::size_t capacity,
                                             std::uint32_t timeout_ms) = 0;

    /// @brief 清理数据端点 halt（`LIBUSB_ERROR_PIPE` / 传输被取消后必须调用）。
    virtual Result<void> clear_data_halt() = 0;
};

/// @brief 一帧完整收到的结果：leader 元数据 + 校验通过的载荷长度。
struct UvspFrame {
    UvspLeader leader;
    std::uint64_t payload_size = 0;
};

/**
 * @brief 按 SI 协商参数从数据端点拼出一帧。
 *
 * 收帧顺序：leader（52 B）→ 载荷（`payload_count` 块 `payload_size` + 末块
 * `transfer1_size`）→ trailer（32 B）。三段的长度都来自协商值而不是设备实际发送
 * 长度，因此失步会立刻以 magic/长度不符暴露，不会把下一帧的字节当成本帧载荷。
 *
 * 超时语义：`timeout_ms` 是整帧预算，首字节未到时返回 `kTimeout`（调用方据此统计
 * 「没出图」而不是错误）；已经收到 leader 后中途超时返回 `kInternal` 并清理端点
 * halt，避免把半帧留在端点里。
 */
class UvspFrameReader {
  public:
    /**
     * @param endpoint 数据端点，必须比 reader 活得久。
     * @param parameters `compute_si_parameters()` 的结果（也是写进 SIRM 的那组值）。
     */
    UvspFrameReader(StreamEndpoint& endpoint, const SiParameters& parameters);

    /**
     * @brief 收一帧并写入 `buffer`。
     *
     * @param buffer 目标缓冲；容量必须 ≥ `parameters.payload_size` 对应的整帧字节数。
     * @param capacity 缓冲容量。
     * @param timeout_ms 整帧预算。
     * @return 收到的帧；`capacity` 不足返回 `kFrameTooLarge`，leader 首字节超时返回
     * `kTimeout`，magic/长度不符或收帧中途超时返回 `kInternal`（并清一次数据端点
     * halt 以重建会话）。像素格式不在支持范围由适配层映射为 `kNotSupported`。
     */
    Result<UvspFrame> read(std::uint8_t* buffer, std::size_t capacity, std::uint32_t timeout_ms);

    /// @brief 协商参数（只读）。
    const SiParameters& parameters() const noexcept {
        return parameters_;
    }

  private:
    /// 收满 `size` 字节；每次传输只花整帧预算的剩余部分。
    Result<void> receive_exact(std::uint8_t* buffer, std::size_t size, std::string_view what);
    /// 把剩余载荷读掉丢弃，避免半帧污染下一帧（容量不足或非图像帧时使用）。
    Result<void> drain_payload(std::uint64_t remaining);
    /// 整帧预算的剩余毫秒数；0 表示预算耗尽。
    std::uint32_t remaining_ms() const noexcept;

    StreamEndpoint& endpoint_;
    SiParameters parameters_;
    std::array<std::uint8_t, kUvspLeaderSize> leader_bytes_{};
    std::array<std::uint8_t, kUvspTrailerSize> trailer_bytes_{};
    /// 本次 `read()` 的整帧截止时刻（steady_clock）。
    std::chrono::steady_clock::time_point deadline_{};
};

/**
 * @brief 一次 USB3 Vision 取流会话：SIRM 协商 + 启停 + 逐帧读取。
 *
 * 状态机：`start()` 成功后 `streaming()` 为真，`read_frame()` 可反复调用；
 * `stop()` 幂等，析构时尽力停流（不抛异常）。start 失败会回滚到停止态，不会把
 * 设备留在「采集开着但没人读」的状态。
 *
 * 线程模型：非线程安全，取流线程独占；控制面寄存器访问与 `U3vControl` 共用同一条
 * 控制通道，因此 `start()/stop()` 只能在取流线程外调用（`Camera` 的 start/stop 路径
 * 已经与取流线程串行）。
 */
class UvspSession {
  public:
    /**
     * @param control 控制面寄存器接缝（GenCP），必须比会话活得久。
     * @param endpoint 数据面端点，同上。
     */
    UvspSession(RegisterIo& control, StreamEndpoint& endpoint);
    ~UvspSession();

    UvspSession(const UvspSession&) = delete;
    UvspSession& operator=(const UvspSession&) = delete;

    /**
     * @brief 起流：读 SBRM/SIRM、停-启采集、写 SI 参数、打开数据流。
     *
     * @param sbrm_address ABRM 声明的 SBRM 地址；为 0 时读 ABRM 0x1d8 兜底。
     * @param maximum_transfer_size 主机单次 bulk IN 上限。
     */
    Result<void> start(std::uint64_t sbrm_address,
                       std::uint32_t maximum_transfer_size = kDefaultMaximumTransferSize);

    /// @brief 停流：`AcquisitionStop=1` → `control=0` → 清数据端点 halt；未在取流时无操作。
    Result<void> stop();

    /// @brief 是否已起流（`control=1` 且尚未 stop）。
    bool streaming() const noexcept {
        return streaming_;
    }

    /// @brief 本次协商结果；未 start 时为默认值。
    const SiParameters& parameters() const noexcept {
        return parameters_;
    }

    /// @brief SIRM 地址；未 start 时为 0。
    std::uint64_t sirm_address() const noexcept {
        return sirm_address_;
    }

    /// @brief 收一帧；语义见 `UvspFrameReader::read()`。
    Result<UvspFrame> read_frame(std::uint8_t* buffer, std::size_t capacity,
                                 std::uint32_t timeout_ms);

  private:
    /// 读 u32 寄存器（4 B 对齐）。
    Result<std::uint32_t> read_u32(std::uint64_t address, std::string_view what);
    /// 读 u64 寄存器（8 B 对齐）。
    Result<std::uint64_t> read_u64(std::uint64_t address, std::string_view what);
    /// 写 u32 寄存器。
    Result<void> write_u32(std::uint64_t address, std::uint32_t value, std::string_view what);
    /// 起流失败时的回滚：停止采集、关闭数据流、清 halt；错误一律忽略。
    void rollback() noexcept;

    RegisterIo& control_;
    StreamEndpoint& endpoint_;
    std::uint64_t sbrm_address_ = 0;
    std::uint64_t sirm_address_ = 0;
    SiParameters parameters_{};
    bool streaming_ = false;
};

} // namespace diesel::platform::driver::hikvision::u3v

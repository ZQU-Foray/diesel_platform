#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

#include "diesel/platform/result/result.hpp"
#include "hikvision/mvs_api.hpp"
#include "hikvision/u3v/transport.hpp"

namespace diesel::platform::driver::hikvision::u3v {

class NodeAccess;
class RegisterIo;

} // namespace diesel::platform::driver::hikvision::u3v

namespace diesel::platform::driver::hikvision::detail {

/**
 * @brief 无 MVS 的 USB3 Vision 后端：把 U3V 控制通道接到 `MvsApi` 上。
 *
 * 控制通道（枚举 / 打开 / GenICam 节点读写）走 libusb + ABRM + manifest，
 * 不依赖 MVS SDK。取流（GVSP）由 `u3v::UvspSession` 承担：SIRM 协商 + UVSP 帧组装
 * 已实现；只有缺数据端点、或像素格式不在支持范围等分支才返回 `kNotSupported`，
 * 绝不假装成功。
 *
 * 两种构造方式：
 * - 默认构造：打开时用 `u3v::U3vControl` 真机枚举/打开，读 manifest 建节点模型；
 * - 注入构造：测试传入伪 `RegisterIo`、设备描述与已建好的 `NodeAccess`，
 *   全程不碰 USB，用于验证 `MvsApi` 适配与 `Camera` 配置映射。
 *
 * 线程模型：与 `MvsApi` 约定一致，句柄由一个控制线程使用；枚举缓存的访问加锁。
 */
class NativeMvsApi final : public MvsApi {
  public:
    NativeMvsApi();
    ~NativeMvsApi() override;

    NativeMvsApi(const NativeMvsApi&) = delete;
    NativeMvsApi& operator=(const NativeMvsApi&) = delete;

    /**
     * @brief 注入构造：跳过 libusb，直接用给定节点模型。
     *
     * @param io 伪寄存器接缝，必须比 `NativeMvsApi` 活得久（测试持有）。
     * @param device 枚举时应返回的设备描述。
     * @param nodes 已由同一模型建立的节点访问器；为空时 `open_device()` 失败。
     * @param stream 伪数据端点（S4 取流测试用）；为空时 `start_grabbing()` 按
     *        「没有数据端点」失败。只在第一个 `create_handle()` 上生效。
     */
    NativeMvsApi(std::shared_ptr<u3v::RegisterIo> io, DeviceDescriptor device,
                 std::unique_ptr<u3v::NodeAccess> nodes,
                 std::unique_ptr<u3v::StreamEndpoint> stream = nullptr);

    /// @brief 是否处于注入模式（测试用）。
    bool injected() const noexcept;

    Result<std::vector<DeviceDescriptor>> enumerate(adapted::Transport transport) override;

    Result<void*> create_handle(const DeviceDescriptor& device) override;

    void destroy_handle(void* handle) noexcept override;

    Result<void> open_device(void* handle) override;

    Result<void> close_device(void* handle) override;

    void register_exception(void* handle, ExceptionCallback callback, void* user) override;

    Result<void> set_int(void* handle, std::string_view node, std::int64_t value) override;

    Result<std::int64_t> get_int(void* handle, std::string_view node) override;

    Result<void> set_float(void* handle, std::string_view node, double value) override;

    Result<double> get_float(void* handle, std::string_view node) override;

    Result<void> set_bool(void* handle, std::string_view node, bool value) override;

    Result<bool> get_bool(void* handle, std::string_view node) override;

    Result<void> set_enum_by_string(void* handle, std::string_view node,
                                    std::string_view value) override;

    Result<std::string> get_enum(void* handle, std::string_view node) override;

    Result<void> set_image_node_count(void* handle, std::uint32_t count) override;

    Result<void> start_grabbing(void* handle) override;

    Result<void> stop_grabbing(void* handle) override;

    Result<std::unique_ptr<FrameView>> get_frame(void* handle, std::uint32_t timeout_ms) override;

    void free_frame(void* handle, std::unique_ptr<FrameView> frame) noexcept override;

    Result<std::uint32_t> optimal_packet_size(void* handle) override;

    Result<void> trigger_software(void* handle) override;

    std::uint32_t sdk_version() const noexcept override;

  private:
    struct Handle;

    /// 把宽松的 `void*` 校验成自己的句柄；空指针与错误 magic 都返回 kInvalidArgument。
    Result<Handle*> handle_of(void* handle) const;

    /// 取当前打开会话的节点访问器；未打开返回 kNotOpen。
    Result<u3v::NodeAccess*> nodes_of(Handle& handle) const;

    /// 真机打开：U3vControl → manifest → XML → FeatureModel → NodeAccess。
    Result<void> open_real(Handle& handle);

    /// 打开失败时补充 udev 权限诊断（只在 kPermissionDenied 时）。
    Error annotate_open_error(Error error, const DeviceDescriptor& device) const;

    /// 按 serial 从最近一次枚举缓存里找 bus/address，用于权限提示。
    u3v::U3vDeviceInfo cached_device(std::string_view serial) const;

    std::shared_ptr<u3v::RegisterIo> injected_io_;
    DeviceDescriptor injected_device_;
    std::unique_ptr<u3v::NodeAccess> injected_nodes_;
    std::unique_ptr<u3v::StreamEndpoint> injected_stream_;

    /// 最近一次枚举结果，用于 DeviceDescriptor → bus/address 映射。
    mutable std::mutex cache_mutex_;
    std::vector<u3v::U3vDeviceInfo> last_enumerated_;
};

/**
 * @brief 构造无 MVS 的 USB3 Vision 后端。
 *
 * 即使本机没有相机也返回可用对象：`enumerate()` 在无设备时返回空列表，
 * 不把「没插相机」当成错误。
 */
std::shared_ptr<MvsApi> make_native_mvs_api();

/// @brief ABRM 里 DeviceVersion 的地址（USB3 Vision 1.2 §B.4）。
inline constexpr std::uint64_t kAbrmDeviceVersionAddress = 0xC4;
/// @brief DeviceVersion 是 64 B 定长字符串。
inline constexpr std::size_t kAbrmDeviceVersionLength = 64;

/// @brief 仓库/安装前缀下的 udev 规则候选路径（存在的第一个；都不存在时返回安装路径）。
std::string usb3_rule_path();

/**
 * @brief 把「权限不足」错误补成可执行的 udev 诊断。
 *
 * 输出包含：设备节点路径、节点不存在/权限位/plugdev 组状态、规则文件路径、
 * 安装命令。`device_node` 可为空（只知道权限错误、不知道具体设备时）。
 */
Error append_usb3_permission_hint(Error error, std::string_view device_node);

/// @brief 拼 `/dev/bus/usb/BBB/DDD`；bus/address 为 0 时返回空串。
std::string usb3_device_node(std::uint8_t bus_number, std::uint8_t device_address);

/**
 * @brief USB3 打开定位计划：serial 优先，bus/address 兜底。
 *
 * 非 root 场景下枚举可能读不到序列号（或 ABRM 打不开），此时只能按 USB 位置直开。
 * 把「按什么打开」抽成纯函数，是为了让这条链在没有相机的单测里也能被钉住。
 */
struct Usb3OpenPlan {
    /// 非空表示先按 serial 打开。
    std::string serial;
    /// 与 `device_address` 同时非 0 表示串号路径失败后可按位置直开。
    std::uint8_t bus_number = 0;
    std::uint8_t device_address = 0;

    bool has_serial() const noexcept {
        return !serial.empty();
    }

    bool has_address() const noexcept {
        return bus_number != 0 && device_address != 0;
    }
};

/**
 * @brief 由枚举描述推导打开顺序。
 * @return 两者都缺失时返回 `kUnavailable`（并说明是枚举信息不完整，不是参数错误）。
 */
Result<Usb3OpenPlan> plan_usb3_open(const DeviceDescriptor& device);

/**
 * @brief 给打开失败补 udev 诊断。
 *
 * 只有 `kPermissionDenied` 才追加「设备节点/规则/udevadm」提示；`kBusy`（-6）、
 * `kDisconnected` 等原样返回，避免把占用误报成权限问题。
 */
Error annotate_usb3_open_error(Error error, std::string_view device_node);

} // namespace diesel::platform::driver::hikvision::detail

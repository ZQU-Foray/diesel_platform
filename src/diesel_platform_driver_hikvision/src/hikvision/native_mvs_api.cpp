#include "hikvision/native_mvs_api.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <grp.h>
#include <limits>
#include <new>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <utility>

#include "hikvision/u3v/control.hpp"
#include "hikvision/u3v/features.hpp"
#include "hikvision/u3v/manifest.hpp"
#include "hikvision/u3v/nodes.hpp"
#include "hikvision/u3v/xml.hpp"
#include "hikvision/usb3_permissions.hpp"

namespace diesel::platform::driver::hikvision::detail {

namespace {

/// @brief 句柄魔数（"UNV3"），用于拒绝把别的后端句柄传进来。
constexpr std::uint32_t kNativeHandleMagic = 0x554E5633U;

constexpr const char* kGvspUnsupported =
    "USB3 Vision GVSP 取流未实现（S4）：原生后端当前只打通控制通道，"
    "不支持取流；请使用 GigE 相机或等待 S4。";

Error unsupported(const char* detail) {
    return make_error(ErrorCode::kNotSupported, std::string(kGvspUnsupported) + detail);
}

std::string trim_fixed_string(const std::vector<std::uint8_t>& bytes) {
    std::size_t size = 0;
    while (size < bytes.size() && bytes[size] != 0) {
        ++size;
    }
    std::string text(reinterpret_cast<const char*>(bytes.data()), size);
    while (!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\n' ||
                             text.back() == '\r')) {
        text.pop_back();
    }
    return text;
}

std::string read_firmware_version(u3v::U3vControl& control) {
    auto bytes = control.read_register(kAbrmDeviceVersionAddress, kAbrmDeviceVersionLength);
    if (!bytes.ok()) {
        return {};
    }
    return trim_fixed_string(bytes.value());
}

/// @brief 给写失败补上「节点名 + 期望值」，满足 S3 验收的错误文案要求。
Result<void> with_expected_value(Result<void> result, std::string_view node,
                                 std::string_view value) {
    if (result.ok()) {
        return result;
    }
    Error error = result.error();
    error.message += "（节点 " + std::string(node) + "，期望值 " + std::string(value) + "）";
    return Result<void>::failure(std::move(error));
}

std::string describe_double(double value) {
    std::ostringstream stream;
    stream.precision(10);
    stream << value;
    return stream.str();
}

bool user_in_group(std::string_view group_name) {
    struct group* group = ::getgrnam(std::string(group_name).c_str());
    if (group == nullptr) {
        return false;
    }
    const int count = ::getgroups(0, nullptr);
    if (count <= 0) {
        return false;
    }
    std::vector<gid_t> groups(static_cast<std::size_t>(count));
    const int actual = ::getgroups(count, groups.data());
    if (actual < 0) {
        return false;
    }
    groups.resize(static_cast<std::size_t>(actual));
    return std::find(groups.begin(), groups.end(), group->gr_gid) != groups.end();
}

std::string group_name_of(gid_t gid) {
    struct group* group = ::getgrgid(gid);
    return group == nullptr ? std::string() : std::string(group->gr_name);
}

// 排完序后把 index 重编成最终下标；DeviceDescriptor::index 只用于诊断。
void renumber(std::vector<DeviceDescriptor>& devices) {
    for (std::size_t i = 0; i < devices.size(); ++i) {
        devices[i].index = static_cast<std::uint32_t>(i);
    }
}

} // namespace

struct NativeMvsApi::Handle {
    std::uint32_t magic = kNativeHandleMagic;
    DeviceDescriptor device;
    bool opened = false;
    bool injected = false;

    std::unique_ptr<u3v::U3vControl> control;
    u3v::FeatureModel model;
    std::unique_ptr<u3v::NodeAccess> nodes;

    ExceptionCallback exception_callback = nullptr;
    void* exception_user = nullptr;
};

NativeMvsApi::NativeMvsApi() = default;

NativeMvsApi::NativeMvsApi(std::shared_ptr<u3v::RegisterIo> io, DeviceDescriptor device,
                           std::unique_ptr<u3v::NodeAccess> nodes)
    : injected_io_(std::move(io)), injected_device_(std::move(device)),
      injected_nodes_(std::move(nodes)) {
}

NativeMvsApi::~NativeMvsApi() = default;

bool NativeMvsApi::injected() const noexcept {
    return injected_io_ != nullptr;
}

Result<std::vector<DeviceDescriptor>> NativeMvsApi::enumerate(adapted::Transport transport) {
    if (transport == adapted::Transport::kGigE) {
        return std::vector<DeviceDescriptor>{};
    }
    if (injected_io_ != nullptr) {
        return std::vector<DeviceDescriptor>{injected_device_};
    }

    auto enumerated = u3v::U3vControl::enumerate();
    if (!enumerated.ok()) {
        return Result<std::vector<DeviceDescriptor>>(enumerated.error());
    }

    {
        std::lock_guard<std::mutex> lock(cache_mutex_);
        last_enumerated_ = enumerated.value();
    }

    std::vector<DeviceDescriptor> devices;
    devices.reserve(enumerated.value().size());
    for (std::size_t i = 0; i < enumerated.value().size(); ++i) {
        const u3v::U3vDeviceInfo& info = enumerated.value()[i];
        DeviceDescriptor descriptor;
        descriptor.serial =
            info.serial_number.empty() ? info.usb_serial_number : info.serial_number;
        descriptor.model = info.model_name.empty() ? info.product : info.model_name;
        descriptor.transport = adapted::Transport::kUsb3;
        descriptor.vendor_id = info.vendor_id;
        descriptor.product_id = info.product_id;
        descriptor.bus_number = info.bus_number;
        descriptor.device_address = info.device_address;
        descriptor.open_error = info.open_error;
        descriptor.open_error_code = info.open_error_code;
        descriptor.net_export = -1;
        descriptor.index = static_cast<std::uint32_t>(i);

        if (info.abrm_readable) {
            // 再打开一次只为取 DeviceVersion；失败不影响枚举结果。
            u3v::U3vControl probe;
            if (probe.open(info).ok()) {
                descriptor.firmware = read_firmware_version(probe);
                probe.close();
            }
        }
        devices.push_back(std::move(descriptor));
    }

    std::stable_sort(devices.begin(), devices.end(),
                     [](const DeviceDescriptor& left, const DeviceDescriptor& right) {
                         if (left.serial != right.serial) {
                             return left.serial < right.serial;
                         }
                         if (left.model != right.model) {
                             return left.model < right.model;
                         }
                         return left.index < right.index;
                     });
    renumber(devices);
    return devices;
}

Result<void*> NativeMvsApi::create_handle(const DeviceDescriptor& device) {
    if (device.transport != adapted::Transport::kUsb3) {
        return Result<void*>::failure(make_error(
            ErrorCode::kInvalidArgument,
            "NativeMvsApi 只能处理 USB3 Vision 设备；请按 enumerate() 返回的 transport 分派"));
    }
    if (injected_io_ != nullptr && injected_nodes_ == nullptr) {
        return Result<void*>::failure(
            make_error(ErrorCode::kInternal, "注入模式缺少 NodeAccess，无法打开节点"));
    }

    std::unique_ptr<Handle> handle(new (std::nothrow) Handle());
    if (handle == nullptr) {
        return Result<void*>::failure(
            make_error(ErrorCode::kInternal, "NativeMvsApi 句柄分配失败"));
    }
    handle->device = device;
    handle->injected = injected_io_ != nullptr;
    return static_cast<void*>(handle.release());
}

void NativeMvsApi::destroy_handle(void* raw) noexcept {
    if (raw == nullptr) {
        return;
    }
    Handle* handle = static_cast<Handle*>(raw);
    if (handle->magic != kNativeHandleMagic) {
        return;
    }
    if (handle->opened) {
        static_cast<void>(close_device(raw));
    }
    handle->magic = 0;
    delete handle;
}

Result<NativeMvsApi::Handle*> NativeMvsApi::handle_of(void* raw) const {
    if (raw == nullptr) {
        return Result<Handle*>::failure(make_error(ErrorCode::kInvalidArgument, "相机句柄为空"));
    }
    Handle* handle = static_cast<Handle*>(raw);
    if (handle->magic != kNativeHandleMagic) {
        return Result<Handle*>::failure(
            make_error(ErrorCode::kInvalidArgument, "相机句柄不是 NativeMvsApi 句柄"));
    }
    return handle;
}

Result<u3v::NodeAccess*> NativeMvsApi::nodes_of(Handle& handle) const {
    if (!handle.opened) {
        return Result<u3v::NodeAccess*>::failure(
            make_error(ErrorCode::kNotOpen, "USB3 相机尚未打开"));
    }
    u3v::NodeAccess* nodes = handle.injected ? injected_nodes_.get() : handle.nodes.get();
    if (nodes == nullptr) {
        return Result<u3v::NodeAccess*>::failure(
            make_error(ErrorCode::kInternal, "USB3 相机没有可用的 GenICam 节点模型"));
    }
    return nodes;
}

u3v::U3vDeviceInfo NativeMvsApi::cached_device(std::string_view serial) const {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    for (const u3v::U3vDeviceInfo& info : last_enumerated_) {
        if (!serial.empty() && (info.serial_number == serial || info.usb_serial_number == serial)) {
            return info;
        }
    }
    return {};
}

std::string usb3_device_node(std::uint8_t bus_number, std::uint8_t device_address) {
    if (bus_number == 0 || device_address == 0) {
        return {};
    }
    char buffer[64] = {};
    std::snprintf(buffer, sizeof(buffer), "/dev/bus/usb/%03u/%03u",
                  static_cast<unsigned>(bus_number), static_cast<unsigned>(device_address));
    return std::string(buffer);
}

std::string usb3_rule_path() {
    constexpr const char* kEnvName = "DIESEL_USB3_UDEV_RULE";
    const char* override_path = std::getenv(kEnvName);
    if (override_path != nullptr && override_path[0] != '\0' &&
        ::access(override_path, R_OK) == 0) {
        return std::string(override_path);
    }

    const std::string file_name(kUsb3UdevRuleName);
    // 安装前缀在配置期确定（colcon 下不是 /usr/local），提示必须指向真实位置。
#ifdef DIESEL_USB3_UDEV_RULE_DIR
    const std::string installed_dir(DIESEL_USB3_UDEV_RULE_DIR);
#else
    const std::string installed_dir("/usr/local/share/diesel/udev");
#endif
    const std::array<std::string, 4> candidates = {
        installed_dir + "/" + file_name,
        "data/udev/" + file_name,
        "/usr/share/diesel/udev/" + file_name,
        "/usr/local/share/diesel/udev/" + file_name,
    };
    for (const std::string& candidate : candidates) {
        if (::access(candidate.c_str(), R_OK) == 0) {
            return candidate;
        }
    }
    return installed_dir + "/" + file_name;
}

Error append_usb3_permission_hint(Error error, std::string_view device_node) {
    Usb3NodePermission probe;
    probe.device_node = std::string(device_node);
    struct stat status{};
    if (!probe.device_node.empty() && ::stat(probe.device_node.c_str(), &status) == 0) {
        probe.node_exists = true;
        probe.mode = static_cast<std::uint32_t>(status.st_mode & 0777);
        probe.group_writable = (status.st_mode & S_IWGRP) != 0;
        probe.user_writable = ::access(probe.device_node.c_str(), W_OK) == 0;
        probe.group_is_plugdev = group_name_of(status.st_gid) == kUsb3UdevGroup;
    }
    probe.user_in_plugdev = user_in_group(kUsb3UdevGroup);

    const std::string rule_path = usb3_rule_path();
    const Usb3PermissionReport report = make_usb3_permission_report(probe, rule_path);
    error.message += "\nUSB3 权限诊断：" + report.summary;
    if (!report.fix_hint.empty()) {
        error.message += "\n" + report.fix_hint;
    } else if (!probe.user_writable) {
        error.message += "\n" + usb3_rule_install_commands(rule_path);
    }
    return error;
}

Result<Usb3OpenPlan> plan_usb3_open(const DeviceDescriptor& device) {
    Usb3OpenPlan plan;
    plan.serial = device.serial;
    plan.bus_number = device.bus_number;
    plan.device_address = device.device_address;
    if (!plan.has_serial() && !plan.has_address()) {
        return Result<Usb3OpenPlan>::failure(
            make_error(ErrorCode::kInvalidArgument,
                       "USB3 设备缺少序列号，也没有可用的 bus/address（枚举信息不完整），无法打开；"
                       "请重新枚举，或检查 udev 权限后重试"));
    }
    return plan;
}

Error annotate_usb3_open_error(Error error, std::string_view device_node) {
    if (error.code != ErrorCode::kPermissionDenied) {
        return error;
    }
    return append_usb3_permission_hint(std::move(error), device_node);
}

Error NativeMvsApi::annotate_open_error(Error error, const DeviceDescriptor& device) const {
    if (error.code != ErrorCode::kPermissionDenied) {
        return error;
    }
    // descriptor 自带 bus/address（枚举时填入），优先用它拼 /dev/bus/usb；旧调用方
    // 只填了 serial 时再回查枚举缓存。
    std::string node = usb3_device_node(device.bus_number, device.device_address);
    if (node.empty()) {
        const u3v::U3vDeviceInfo info = cached_device(device.serial);
        node = usb3_device_node(info.bus_number, info.device_address);
    }
    return annotate_usb3_open_error(std::move(error), node);
}

Result<void> NativeMvsApi::open_real(Handle& handle) {
    auto control = std::make_unique<u3v::U3vControl>();
    const DeviceDescriptor& descriptor = handle.device;

    const auto plan = plan_usb3_open(descriptor);
    if (!plan.ok()) {
        return Result<void>::failure(plan.error());
    }

    // serial 优先；serial 为空或按 serial 打不开时，落到 bus/address 直开（非 root
    // 场景枚举读不到序列号时，这是唯一能拿到真实 libusb 错误码的路径）。
    Result<void> opened =
        Result<void>::failure(make_error(ErrorCode::kInvalidArgument, "未尝试打开"));
    if (plan.value().has_serial()) {
        opened = control->open_by_serial(plan.value().serial);
    }
    if (!opened.ok() && plan.value().has_address()) {
        opened = control->open_by_address(plan.value().bus_number, plan.value().device_address);
    }
    if (!opened.ok()) {
        return Result<void>::failure(annotate_open_error(opened.error(), descriptor));
    }

    const u3v::U3vDeviceInfo& info = control->device();
    if (!info.model_name.empty()) {
        handle.device.model = info.model_name;
    }
    if (!info.serial_number.empty()) {
        handle.device.serial = info.serial_number;
    }
    if (info.vendor_id != 0) {
        handle.device.vendor_id = info.vendor_id;
    }
    if (info.product_id != 0) {
        handle.device.product_id = info.product_id;
    }
    handle.device.firmware = read_firmware_version(*control);

    std::uint64_t table_address = control->manifest_address();
    if (table_address == 0) {
        // ABRM 未声明时按 USB3 Vision 规范默认值兜底；真机实测也是 0x60000。
        table_address = u3v::kManifestTableAddress;
    }

    auto xml = u3v::read_genicam_xml(control->register_io(), table_address);
    if (!xml.ok()) {
        control->close();
        return Result<void>::failure(
            make_error(ErrorCode::kInvalidArgument, "读取 USB3 相机 GenICam XML 失败（manifest @" +
                                                        std::to_string(table_address) + "）：" +
                                                        xml.error().message));
    }
    auto root = u3v::parse_xml(xml.value());
    if (!root.ok()) {
        control->close();
        return Result<void>::failure(
            make_error(ErrorCode::kInvalidArgument,
                       "解析 USB3 相机 GenICam XML 失败：" + root.error().message));
    }
    auto model = u3v::build_feature_model(root.value());
    if (!model.ok()) {
        control->close();
        return Result<void>::failure(make_error(
            ErrorCode::kInvalidArgument, "构建 USB3 相机节点模型失败：" + model.error().message));
    }

    handle.model = std::move(model.value());
    handle.nodes = std::make_unique<u3v::NodeAccess>(control->register_io(), handle.model);
    handle.control = std::move(control);
    handle.opened = true;
    return Result<void>::success();
}

Result<void> NativeMvsApi::open_device(void* raw) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    Handle& state = *handle.value();
    if (state.opened) {
        return Result<void>::failure(
            make_error(ErrorCode::kAlreadyOpen, "USB3 相机已经打开：" + state.device.serial));
    }
    if (state.injected) {
        state.opened = true;
        return Result<void>::success();
    }
    return open_real(state);
}

Result<void> NativeMvsApi::close_device(void* raw) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    Handle& state = *handle.value();
    if (!state.opened) {
        return Result<void>::success();
    }
    state.opened = false;
    state.nodes.reset();
    state.model = u3v::FeatureModel();
    if (state.control != nullptr) {
        state.control->close();
        state.control.reset();
    }
    return Result<void>::success();
}

void NativeMvsApi::register_exception(void* raw, ExceptionCallback callback, void* user) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return;
    }
    handle.value()->exception_callback = callback;
    handle.value()->exception_user = user;
}

Result<void> NativeMvsApi::set_int(void* raw, std::string_view node, std::int64_t value) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<void>::failure(nodes.error());
    }
    return with_expected_value(nodes.value()->write_int(node, value), node, std::to_string(value));
}

Result<std::int64_t> NativeMvsApi::get_int(void* raw, std::string_view node) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<std::int64_t>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<std::int64_t>::failure(nodes.error());
    }
    return nodes.value()->read_int(node);
}

Result<void> NativeMvsApi::set_float(void* raw, std::string_view node, double value) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<void>::failure(nodes.error());
    }
    return with_expected_value(nodes.value()->write_float(node, value), node,
                               describe_double(value));
}

Result<double> NativeMvsApi::get_float(void* raw, std::string_view node) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<double>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<double>::failure(nodes.error());
    }
    return nodes.value()->read_float(node);
}

Result<void> NativeMvsApi::set_bool(void* raw, std::string_view node, bool value) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<void>::failure(nodes.error());
    }
    return with_expected_value(nodes.value()->write_bool(node, value), node,
                               value ? "true" : "false");
}

Result<bool> NativeMvsApi::get_bool(void* raw, std::string_view node) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<bool>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<bool>::failure(nodes.error());
    }
    return nodes.value()->read_bool(node);
}

Result<void> NativeMvsApi::set_enum_by_string(void* raw, std::string_view node,
                                              std::string_view value) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<void>::failure(nodes.error());
    }
    return with_expected_value(nodes.value()->write_enum(node, value), node, value);
}

Result<std::string> NativeMvsApi::get_enum(void* raw, std::string_view node) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<std::string>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<std::string>::failure(nodes.error());
    }
    return nodes.value()->read_enum_name(node);
}

Result<void> NativeMvsApi::set_image_node_count(void* raw, std::uint32_t count) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    if (!handle.value()->opened) {
        return Result<void>::failure(
            make_error(ErrorCode::kNotOpen, "USB3 相机尚未打开，不能设置缓冲数"));
    }
    static_cast<void>(count);
    // 缓冲数是 GVSP 取流参数；控制通道阶段没有缓冲可设，保持空操作而不是报错。
    return Result<void>::success();
}

Result<void> NativeMvsApi::start_grabbing(void* raw) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    if (!handle.value()->opened) {
        return Result<void>::failure(
            make_error(ErrorCode::kNotOpen, "USB3 相机尚未打开，不能启动取流"));
    }
    return Result<void>::failure(unsupported("；相机状态保持不变。"));
}

Result<void> NativeMvsApi::stop_grabbing(void* raw) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    if (!handle.value()->opened) {
        return Result<void>::failure(
            make_error(ErrorCode::kNotOpen, "USB3 相机尚未打开，没有可停止的取流"));
    }
    // 从未进入取流状态，stop 是幂等的无害操作。
    return Result<void>::success();
}

Result<std::unique_ptr<FrameView>> NativeMvsApi::get_frame(void* raw, std::uint32_t timeout_ms) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<std::unique_ptr<FrameView>>::failure(handle.error());
    }
    static_cast<void>(timeout_ms);
    return Result<std::unique_ptr<FrameView>>::failure(unsupported("，没有帧可取。"));
}

void NativeMvsApi::free_frame(void* raw, std::unique_ptr<FrameView> frame) noexcept {
    static_cast<void>(raw);
    static_cast<void>(frame);
}

Result<std::uint32_t> NativeMvsApi::optimal_packet_size(void* raw) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<std::uint32_t>::failure(handle.error());
    }
    return Result<std::uint32_t>::failure(
        make_error(ErrorCode::kNotSupported, "optimal_packet_size 仅对 GigE Vision 有意义"));
}

Result<void> NativeMvsApi::trigger_software(void* raw) {
    auto handle = handle_of(raw);
    if (!handle.ok()) {
        return Result<void>::failure(handle.error());
    }
    auto nodes = nodes_of(*handle.value());
    if (!nodes.ok()) {
        return Result<void>::failure(nodes.error());
    }
    return nodes.value()->execute("TriggerSoftware");
}

std::uint32_t NativeMvsApi::sdk_version() const noexcept {
    return 0;
}

std::shared_ptr<MvsApi> make_native_mvs_api() {
    return std::make_shared<NativeMvsApi>();
}

} // namespace diesel::platform::driver::hikvision::detail

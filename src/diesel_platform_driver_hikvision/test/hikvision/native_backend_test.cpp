#include <gtest/gtest.h>

#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "hikvision/camera_factory.hpp"
#include "hikvision/native_mvs_api.hpp"
#include "hikvision/u3v/features.hpp"
#include "hikvision/u3v/nodes.hpp"
#include "hikvision/u3v/register_io.hpp"
#include "hikvision/usb3_permissions.hpp"

namespace diesel::platform::driver::hikvision {
namespace {

using adapted::Transport;
using detail::DeviceDescriptor;

/// @brief 内存寄存器：读返回零填充，写覆盖字节；不模拟设备语义。
class FakeRegisterIo final : public u3v::RegisterIo {
  public:
    Result<std::vector<std::uint8_t>> read(std::uint64_t address, std::size_t size) override {
        if (size == 0) {
            return Result<std::vector<std::uint8_t>>(
                make_error(ErrorCode::kInvalidArgument, "读取长度为 0"));
        }
        std::vector<std::uint8_t> bytes(size, 0);
        for (std::size_t offset = 0; offset < size; ++offset) {
            const auto found = memory_.find(address + offset);
            if (found != memory_.end()) {
                bytes[offset] = found->second;
            }
        }
        return Result<std::vector<std::uint8_t>>(std::move(bytes));
    }

    Result<void> write(std::uint64_t address, const std::uint8_t* data, std::size_t size) override {
        if (data == nullptr && size != 0) {
            return Result<void>::failure(
                make_error(ErrorCode::kInvalidArgument, "写入数据指针为空"));
        }
        writes_.push_back({address, std::vector<std::uint8_t>(data, data + size)});
        for (std::size_t offset = 0; offset < size; ++offset) {
            memory_[address + offset] = data[offset];
        }
        return Result<void>::success();
    }

    /// @brief 便于断言“配置真的落到寄存器”，而不只断言 open() 成功。
    std::uint32_t peek_u32(std::uint64_t address) const {
        std::uint32_t value = 0;
        for (std::size_t offset = 0; offset < 4; ++offset) {
            const auto found = memory_.find(address + offset);
            if (found != memory_.end()) {
                value |= static_cast<std::uint32_t>(found->second) << (8 * offset);
            }
        }
        return value;
    }

    struct WriteRecord {
        std::uint64_t address = 0;
        std::vector<std::uint8_t> data;
    };

    const std::vector<WriteRecord>& writes() const {
        return writes_;
    }

  private:
    std::map<std::uint64_t, std::uint8_t> memory_;
    std::vector<WriteRecord> writes_;
};

u3v::NodeModel integer_node(std::string name, std::uint64_t address, bool writable) {
    u3v::NodeModel node;
    node.name = std::move(name);
    node.display_name = node.name;
    node.kind = u3v::NodeKind::kInteger;
    node.register_type = u3v::RegisterType::kInteger;
    node.readable = true;
    node.writable = writable;
    node.address_known = true;
    node.address = address;
    node.length = 4;
    node.terminal_register = node.name;
    return node;
}

u3v::FeatureModel make_model() {
    u3v::FeatureModel model;
    model.nodes.push_back(integer_node("Width", 0x100, true));
    model.nodes.push_back(integer_node("Height", 0x120, true));
    model.nodes.push_back(integer_node("ReadOnlyWidth", 0x104, false));

    u3v::NodeModel pixel_format = integer_node("PixelFormat", 0x108, true);
    pixel_format.kind = u3v::NodeKind::kEnumeration;
    pixel_format.enum_entries = {{"Mono8", 0x01080001}, {"BayerRG8", 0x01080009}};
    model.nodes.push_back(pixel_format);

    u3v::NodeModel enabled = integer_node("AcquisitionFrameRateEnable", 0x10c, true);
    enabled.kind = u3v::NodeKind::kBoolean;
    model.nodes.push_back(enabled);

    u3v::NodeModel gain;
    gain.name = "Gain";
    gain.display_name = "Gain";
    gain.kind = u3v::NodeKind::kFloat;
    gain.register_type = u3v::RegisterType::kFloat;
    gain.readable = true;
    gain.writable = true;
    gain.address_known = true;
    gain.address = 0x110;
    gain.length = 4;
    gain.terminal_register = "Gain";
    model.nodes.push_back(gain);

    u3v::NodeModel user_id;
    user_id.name = "DeviceUserID";
    user_id.display_name = "DeviceUserID";
    user_id.kind = u3v::NodeKind::kString;
    user_id.register_type = u3v::RegisterType::kString;
    user_id.readable = true;
    user_id.writable = true;
    user_id.address_known = true;
    user_id.address = 0x140;
    user_id.length = 16;
    user_id.terminal_register = "DeviceUserID";
    model.nodes.push_back(user_id);

    u3v::NodeModel exposure_auto = integer_node("ExposureAuto", 0x130, true);
    exposure_auto.kind = u3v::NodeKind::kEnumeration;
    exposure_auto.enum_entries = {{"Off", 0}, {"Once", 1}, {"Continuous", 2}};
    model.nodes.push_back(exposure_auto);

    u3v::NodeModel gain_auto = integer_node("GainAuto", 0x134, true);
    gain_auto.kind = u3v::NodeKind::kEnumeration;
    gain_auto.enum_entries = {{"Off", 0}, {"Once", 1}, {"Continuous", 2}};
    model.nodes.push_back(gain_auto);

    u3v::NodeModel trigger_mode = integer_node("TriggerMode", 0x184, true);
    trigger_mode.kind = u3v::NodeKind::kEnumeration;
    trigger_mode.enum_entries = {{"Off", 0}, {"On", 1}};
    model.nodes.push_back(trigger_mode);

    u3v::NodeModel trigger;
    trigger.name = "TriggerSoftware";
    trigger.display_name = "TriggerSoftware";
    trigger.kind = u3v::NodeKind::kCommand;
    trigger.register_type = u3v::RegisterType::kInteger;
    trigger.readable = false;
    trigger.writable = true;
    trigger.address_known = true;
    trigger.address = 0x180;
    trigger.length = 4;
    trigger.command_value = 1;
    trigger.terminal_register = "TriggerSoftware";
    model.nodes.push_back(trigger);
    return model;
}

DeviceDescriptor make_descriptor() {
    DeviceDescriptor descriptor;
    descriptor.serial = "DB2967158";
    descriptor.model = "MV-CS016-10UC";
    descriptor.transport = Transport::kUsb3;
    descriptor.vendor_id = 0x2bdf;
    descriptor.product_id = 0x0001;
    descriptor.net_export = -1;
    return descriptor;
}

class NativeMvsApiTest : public ::testing::Test {
  protected:
    NativeMvsApiTest()
        : io_(std::make_shared<FakeRegisterIo>()), model_(make_model()),
          api_(std::make_unique<detail::NativeMvsApi>(
              io_, make_descriptor(),
              std::make_unique<u3v::NodeAccess>(*io_, model_, quiet_options()))) {
    }

    static u3v::NodeAccessOptions quiet_options() {
        u3v::NodeAccessOptions options;
        options.sleep = [](std::chrono::milliseconds) {};
        return options;
    }

    std::shared_ptr<FakeRegisterIo> io_;
    u3v::FeatureModel model_;
    std::unique_ptr<detail::NativeMvsApi> api_;
};

TEST_F(NativeMvsApiTest, EnumerateReturnsInjectedUsb3Only) {
    auto usb3 = api_->enumerate(Transport::kUsb3);
    ASSERT_TRUE(usb3.ok()) << usb3.error().message;
    ASSERT_EQ(usb3.value().size(), 1U);
    EXPECT_EQ(usb3.value().front().serial, "DB2967158");
    EXPECT_EQ(usb3.value().front().transport, Transport::kUsb3);

    auto gige = api_->enumerate(Transport::kGigE);
    ASSERT_TRUE(gige.ok());
    EXPECT_TRUE(gige.value().empty());
}

TEST_F(NativeMvsApiTest, RejectsNonUsb3Descriptor) {
    DeviceDescriptor gigE = make_descriptor();
    gigE.transport = Transport::kGigE;
    auto handle = api_->create_handle(gigE);
    ASSERT_FALSE(handle.ok());
    EXPECT_EQ(handle.error().code, ErrorCode::kInvalidArgument);
}

TEST_F(NativeMvsApiTest, NodeAccessRequiresOpen) {
    auto handle = api_->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;

    auto width = api_->get_int(handle.value(), "Width");
    ASSERT_FALSE(width.ok());
    EXPECT_EQ(width.error().code, ErrorCode::kNotOpen);

    api_->destroy_handle(handle.value());
}

TEST_F(NativeMvsApiTest, ForwardsNodeReadsWritesAndWriteChecks) {
    auto handle = api_->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api_->open_device(handle.value()).ok());

    EXPECT_TRUE(api_->set_int(handle.value(), "Width", 1280).ok());
    auto width = api_->get_int(handle.value(), "Width");
    ASSERT_TRUE(width.ok()) << width.error().message;
    EXPECT_EQ(width.value(), 1280);

    EXPECT_TRUE(api_->set_enum_by_string(handle.value(), "PixelFormat", "Mono8").ok());
    auto format = api_->get_enum(handle.value(), "PixelFormat");
    ASSERT_TRUE(format.ok()) << format.error().message;
    EXPECT_EQ(format.value(), "Mono8");

    EXPECT_TRUE(api_->set_bool(handle.value(), "AcquisitionFrameRateEnable", true).ok());
    auto enabled = api_->get_bool(handle.value(), "AcquisitionFrameRateEnable");
    ASSERT_TRUE(enabled.ok()) << enabled.error().message;
    EXPECT_TRUE(enabled.value());

    EXPECT_TRUE(api_->set_float(handle.value(), "Gain", 12.5).ok());
    auto gain = api_->get_float(handle.value(), "Gain");
    ASSERT_TRUE(gain.ok()) << gain.error().message;
    EXPECT_DOUBLE_EQ(gain.value(), 12.5);

    EXPECT_TRUE(api_->trigger_software(handle.value()).ok());

    auto ro = api_->set_int(handle.value(), "ReadOnlyWidth", 7);
    ASSERT_FALSE(ro.ok());
    EXPECT_EQ(ro.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(ro.error().message.find("ReadOnlyWidth"), std::string::npos);

    auto missing = api_->get_int(handle.value(), "NoSuchNode");
    ASSERT_FALSE(missing.ok());
    EXPECT_EQ(missing.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(missing.error().message.find("NoSuchNode"), std::string::npos);

    api_->destroy_handle(handle.value());
}

TEST_F(NativeMvsApiTest, StreamingWithoutDataEndpointIsReported) {
    auto handle = api_->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api_->open_device(handle.value()).ok());

    // 注入模式没有数据端点：取流必须明确说明是「没有数据端点」，
    // 而不是 S4 时代的那句「未实现」——协议层已经实现了，缺的是端点。
    auto started = api_->start_grabbing(handle.value());
    ASSERT_FALSE(started.ok());
    EXPECT_EQ(started.error().code, ErrorCode::kNotSupported);
    EXPECT_NE(started.error().message.find("数据端点"), std::string::npos);

    // get_frame 的前置条件是「已开流」：未开流时报 kNotOpen，grab_loop 不会把它当超时。
    auto frame = api_->get_frame(handle.value(), 10);
    ASSERT_FALSE(frame.ok());
    EXPECT_EQ(frame.error().code, ErrorCode::kNotOpen);

    auto packet = api_->optimal_packet_size(handle.value());
    ASSERT_FALSE(packet.ok());
    EXPECT_EQ(packet.error().code, ErrorCode::kNotSupported);

    EXPECT_TRUE(api_->stop_grabbing(handle.value()).ok());
    EXPECT_TRUE(api_->stop_grabbing(handle.value()).ok());
    EXPECT_TRUE(api_->trigger_software(handle.value()).ok());

    api_->destroy_handle(handle.value());
}

TEST_F(NativeMvsApiTest, CloseResetsNodeAccess) {
    auto handle = api_->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    ASSERT_TRUE(api_->open_device(handle.value()).ok());
    ASSERT_TRUE(api_->set_int(handle.value(), "Width", 640).ok());

    ASSERT_TRUE(api_->close_device(handle.value()).ok());
    auto after_close = api_->get_int(handle.value(), "Width");
    ASSERT_FALSE(after_close.ok());
    EXPECT_EQ(after_close.error().code, ErrorCode::kNotOpen);

    auto reopened = api_->open_device(handle.value());
    ASSERT_TRUE(reopened.ok()) << reopened.error().message;
    auto width = api_->get_int(handle.value(), "Width");
    ASSERT_TRUE(width.ok()) << width.error().message;
    EXPECT_EQ(width.value(), 640);

    api_->destroy_handle(handle.value());
}

TEST_F(NativeMvsApiTest, InjectModeReportsInjectedState) {
    EXPECT_TRUE(api_->injected());

    auto handle = api_->create_handle(make_descriptor());
    ASSERT_TRUE(handle.ok()) << handle.error().message;
    auto before_open = api_->get_int(handle.value(), "Width");
    EXPECT_FALSE(before_open.ok());
    EXPECT_EQ(before_open.error().code, ErrorCode::kNotOpen);
    ASSERT_TRUE(api_->open_device(handle.value()).ok());
    auto width = api_->get_int(handle.value(), "Width");
    EXPECT_TRUE(width.ok()) << width.error().message;
    api_->destroy_handle(handle.value());
}

TEST(Usb3PermissionReport, MissingNodeProducesFixSteps) {
    detail::Usb3NodePermission probe;
    probe.device_node = "/dev/bus/usb/001/004";
    probe.node_exists = false;
    probe.user_in_plugdev = false;
    const detail::Usb3PermissionReport report = detail::make_usb3_permission_report(
        probe, "/usr/share/diesel/udev/99-diesel-usb3vision.rules");
    EXPECT_FALSE(report.sufficient);
    EXPECT_NE(report.summary.find("/dev/bus/usb/001/004"), std::string::npos);
    EXPECT_NE(report.fix_hint.find(std::string(detail::kUsb3UdevRuleName)), std::string::npos);
    EXPECT_NE(report.fix_hint.find("udevadm control --reload-rules"), std::string::npos);
    EXPECT_NE(report.fix_hint.find("usermod -aG plugdev"), std::string::npos);
}

TEST(Usb3PermissionReport, WritableNodeNeedsNoFixHint) {
    detail::Usb3NodePermission probe;
    probe.device_node = "/dev/bus/usb/001/004";
    probe.node_exists = true;
    probe.user_writable = true;
    probe.group_writable = true;
    probe.group_is_plugdev = true;
    probe.user_in_plugdev = true;
    probe.mode = 0660;
    const detail::Usb3PermissionReport report = detail::make_usb3_permission_report(probe, {});
    EXPECT_TRUE(report.sufficient);
    EXPECT_TRUE(report.fix_hint.empty());
    EXPECT_NE(report.summary.find("可写"), std::string::npos);
}

TEST(NativeMvsApiHints, AppendKeepsOriginalMessageAndAddsDiagnosis) {
    Error error = make_error(ErrorCode::kPermissionDenied, "LIBUSB_ERROR_ACCESS");
    const Error hinted =
        detail::append_usb3_permission_hint(std::move(error), "/dev/diesel-missing-node");
    EXPECT_EQ(hinted.code, ErrorCode::kPermissionDenied);
    EXPECT_NE(hinted.message.find("LIBUSB_ERROR_ACCESS"), std::string::npos);
    EXPECT_NE(hinted.message.find("USB3 权限诊断"), std::string::npos);
    EXPECT_NE(hinted.message.find("udevadm control --reload-rules"), std::string::npos);
}

TEST(NativeMvsApiHints, EmptyNodeStillReportsDiagnosis) {
    Error error = make_error(ErrorCode::kPermissionDenied, "LIBUSB_ERROR_ACCESS");
    const Error hinted = detail::append_usb3_permission_hint(std::move(error), {});
    // 空节点必须给可读占位，不能拼出「设备节点  不存在」这种双空格。
    EXPECT_NE(hinted.message.find("设备节点 （未知节点） 不存在"), std::string::npos);
    EXPECT_EQ(hinted.message.find("设备节点  不存在"), std::string::npos);
}

TEST(Usb3OpenPlan, SerialPreferredAndAddressFallback) {
    DeviceDescriptor descriptor = make_descriptor();
    descriptor.bus_number = 4;
    descriptor.device_address = 6;
    auto plan = detail::plan_usb3_open(descriptor);
    ASSERT_TRUE(plan.ok()) << plan.error().message;
    EXPECT_TRUE(plan.value().has_serial());
    EXPECT_EQ(plan.value().serial, "DB2967158");
    EXPECT_TRUE(plan.value().has_address());

    // 非 root 场景：serial 读不到，只剩 bus/address 也要能开。
    descriptor.serial.clear();
    auto address_only = detail::plan_usb3_open(descriptor);
    ASSERT_TRUE(address_only.ok()) << address_only.error().message;
    EXPECT_FALSE(address_only.value().has_serial());
    EXPECT_TRUE(address_only.value().has_address());

    // 两者都缺：不能伪装成参数错误，要说明是枚举信息不完整。
    DeviceDescriptor blank;
    blank.transport = Transport::kUsb3;
    auto missing = detail::plan_usb3_open(blank);
    ASSERT_FALSE(missing.ok());
    EXPECT_EQ(missing.error().code, ErrorCode::kInvalidArgument);
    EXPECT_NE(missing.error().message.find("bus/address"), std::string::npos);
}

TEST(Usb3OpenPlan, PermissionHintOnlyForAccessDenied) {
    const std::string node = detail::usb3_device_node(4, 6);
    EXPECT_EQ(node, "/dev/bus/usb/004/006");

    Error access = make_error(ErrorCode::kPermissionDenied, "LIBUSB_ERROR_ACCESS (-3)");
    const Error hinted = detail::annotate_usb3_open_error(std::move(access), node);
    EXPECT_NE(hinted.message.find("/dev/bus/usb/004/006"), std::string::npos);
    EXPECT_NE(hinted.message.find(std::string(detail::kUsb3UdevRuleName)), std::string::npos);
    EXPECT_NE(hinted.message.find("udevadm control --reload-rules"), std::string::npos);

    // BUSY(-6) 是占用不是权限：错误码与文案都必须保持原样，不能出现 udev 提示。
    Error busy = make_error(ErrorCode::kBusy, "LIBUSB_ERROR_BUSY (-6)");
    const Error untouched = detail::annotate_usb3_open_error(std::move(busy), node);
    EXPECT_EQ(untouched.code, ErrorCode::kBusy);
    EXPECT_EQ(untouched.message, "LIBUSB_ERROR_BUSY (-6)");
}

TEST(Usb3OpenPlan, HidesEmptySerialFromUdevHintButKeepsNode) {
    DeviceDescriptor descriptor = make_descriptor();
    descriptor.serial.clear();
    descriptor.bus_number = 4;
    descriptor.device_address = 6;
    auto plan = detail::plan_usb3_open(descriptor);
    ASSERT_TRUE(plan.ok());
    // open_real：serial 为空时直接按地址开，地址即 udev 提示里的节点。
    EXPECT_EQ(detail::usb3_device_node(plan.value().bus_number, plan.value().device_address),
              "/dev/bus/usb/004/006");
}

TEST(PlatformDispatch, HandlesStayOnCreatingBackend) {
    auto api = detail::make_platform_mvs_api();
    ASSERT_NE(api, nullptr);

#if DIESEL_HIKVISION_HAS_NATIVE_USB3
    // USB3 句柄：native 专属的「S4」错误文案与 kNotOpen 语义证明后续操作没有跑偏。
    auto usb3_handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(usb3_handle.ok()) << usb3_handle.error().message;
    // 句柄必须留在创建它的后端：未 open 时 stop_grabbing 的文案带「USB3 相机」是
    // native 专属；若被路由到 MVS，同一调用会是另一套中文错误。
    auto usb3_stop = api->stop_grabbing(usb3_handle.value());
    ASSERT_FALSE(usb3_stop.ok());
    EXPECT_EQ(usb3_stop.error().code, ErrorCode::kNotOpen);
    EXPECT_NE(usb3_stop.error().message.find("USB3"), std::string::npos);
    auto usb3_width = api->get_int(usb3_handle.value(), "Width");
    ASSERT_FALSE(usb3_width.ok());
    EXPECT_EQ(usb3_width.error().code, ErrorCode::kNotOpen);
    api->destroy_handle(usb3_handle.value());

    DeviceDescriptor gigE = make_descriptor();
    gigE.transport = Transport::kGigE;
    auto gige_handle = api->create_handle(gigE);
#if DIESEL_DRIVER_HIKVISION_HAS_SDK
    // SDK 开启时 GigE 句柄落到 MVS：同样的 stop_grabbing 不能出现 native 的
    // 「USB3 相机」文案，证明句柄没有串后端。
    ASSERT_TRUE(gige_handle.ok()) << gige_handle.error().message;
    auto gige_stop = api->stop_grabbing(gige_handle.value());
    ASSERT_FALSE(gige_stop.ok());
    EXPECT_EQ(gige_stop.error().message.find("USB3"), std::string::npos);
    api->destroy_handle(gige_handle.value());
#else
    ASSERT_FALSE(gige_handle.ok());
    EXPECT_EQ(gige_handle.error().code, ErrorCode::kSdkUnavailable);
#endif
#endif
}

TEST(PlatformDispatch, RoutesUsb3AndGigEToDifferentBackends) {
    auto api = detail::make_platform_mvs_api();
    ASSERT_NE(api, nullptr);

    // kUsb3 直接落到 NativeMvsApi：create_handle 不碰 USB，可安全单测。
    auto usb3_handle = api->create_handle(make_descriptor());
    ASSERT_TRUE(usb3_handle.ok()) << usb3_handle.error().message;
    api->destroy_handle(usb3_handle.value());

    DeviceDescriptor gigE = make_descriptor();
    gigE.transport = Transport::kGigE;
    auto gige_handle = api->create_handle(gigE);
#if DIESEL_DRIVER_HIKVISION_HAS_SDK
    // 启用 MVS 时只验证分派成功，不 open。
    ASSERT_TRUE(gige_handle.ok()) << gige_handle.error().message;
    api->destroy_handle(gige_handle.value());
#else
    ASSERT_FALSE(gige_handle.ok());
    EXPECT_EQ(gige_handle.error().code, ErrorCode::kSdkUnavailable);
#endif
}

TEST(NativeMvsApiIntegration, InjectedBackendDrivesCameraOpenAndApplyConfig) {
    auto io = std::make_shared<FakeRegisterIo>();
    const u3v::FeatureModel model = make_model();
    u3v::NodeAccessOptions options;
    options.sleep = [](std::chrono::milliseconds) {};
    auto nodes = std::make_unique<u3v::NodeAccess>(*io, model, options);
    auto api = std::make_shared<detail::NativeMvsApi>(io, make_descriptor(), std::move(nodes));

    adapted::CameraConfig config;
    config.selector.transport = Transport::kAny;
    config.selector.serial = "DB2967158";
    config.width = 720;
    config.height = 540;

    auto camera = detail::make_camera(config, api);
    ASSERT_TRUE(camera.ok()) << camera.error().message;
    const auto opened = camera.value()->open();
    ASSERT_TRUE(opened.ok()) << opened.error().message;
    EXPECT_EQ(camera.value()->state(), adapted::DeviceState::kOpen);

    const auto info = camera.value()->info();
    EXPECT_EQ(info.serial, "DB2967158");
    EXPECT_EQ(info.model, "MV-CS016-10UC");
    EXPECT_EQ(info.transport, Transport::kUsb3);

    // apply_config 不能只是返回 ok：Width/Height 必须真的写进寄存器（读回值来自
    // FakeRegisterIo 内存）。把 apply_config 改成空实现时这两条断言会失败。
    EXPECT_EQ(io->peek_u32(0x100), 720U);
    EXPECT_EQ(io->peek_u32(0x120), 540U);
    bool wrote_width = false;
    bool wrote_height = false;
    for (const auto& write : io->writes()) {
        if (write.address == 0x100 && write.data.size() == 4U) {
            wrote_width = true;
        }
        if (write.address == 0x120 && write.data.size() == 4U) {
            wrote_height = true;
        }
    }
    EXPECT_TRUE(wrote_width);
    EXPECT_TRUE(wrote_height);

    EXPECT_TRUE(camera.value()->close().ok());
    EXPECT_EQ(camera.value()->state(), adapted::DeviceState::kClosed);
}

} // namespace
} // namespace diesel::platform::driver::hikvision

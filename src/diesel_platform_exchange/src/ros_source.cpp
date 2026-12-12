#include "diesel/platform/exchange/ros.hpp"

#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <utility>

#include "diesel/platform/adapted/camera.hpp"
#include "diesel/platform/exchange/binding.hpp"
#include "diesel/platform/time/timestamp.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "sensor_msgs/image_encodings.hpp"

namespace diesel::platform::exchange {
namespace {

/// @brief 节流日志用的时钟：只用于限频，不参与任何时间语义推导。
rclcpp::Clock& steady_clock() {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}

/// @brief Adapted 像素格式 → `sensor_msgs::image_encodings` 名。
///
/// 返回空串表示「本通道无法忠实表达该格式」。调用方**不得**再拿一个近似编码顶上：
/// `sensor_msgs/Image` 只承载编码名与原始字节，订阅端据编码名反推每像素字节数。
/// 标错编码不是「精度差一点」，而是让订阅端按错误的步长解读真实载荷——YUV422 每
/// 像素 2 字节会被当成 mono8 的 1 字节读取，画面直接花掉，且没有任何错误信号。
/// 空的唯一合法处理是拒绝发布（见 `to_image_msg`）。
std::string_view encoding_of(adapted::PixelFormat format) noexcept {
    switch (format) {
    case adapted::PixelFormat::kMono8:
        return sensor_msgs::image_encodings::MONO8;
    case adapted::PixelFormat::kMono10:
    case adapted::PixelFormat::kMono12:
        return sensor_msgs::image_encodings::MONO16;
    case adapted::PixelFormat::kBayerRG8:
        return sensor_msgs::image_encodings::BAYER_RGGB8;
    case adapted::PixelFormat::kBayerGR8:
        return sensor_msgs::image_encodings::BAYER_GRBG8;
    case adapted::PixelFormat::kBayerGB8:
        return sensor_msgs::image_encodings::BAYER_GBRG8;
    case adapted::PixelFormat::kBayerBG8:
        return sensor_msgs::image_encodings::BAYER_BGGR8;
    case adapted::PixelFormat::kRgb8:
        return sensor_msgs::image_encodings::RGB8;
    case adapted::PixelFormat::kBgr8:
        return sensor_msgs::image_encodings::BGR8;
    // 以下格式在 `sensor_msgs/image_encodings` 里没有能如实描述其每像素布局的名字：
    // 10/12 位 Bayer 的存储宽度与位打包方式随驱动而定，YUV422 是 2 字节/像素的色差
    // 格式。给它们套 `mono16` / `mono8` 都会让订阅端按错误步长读载荷，因此返回空串，
    // 由 `to_image_msg` / `read()` 拒绝发布并给出可诊断的错误，而不是发一帧坏数据。
    case adapted::PixelFormat::kBayerRG10:
    case adapted::PixelFormat::kBayerRG12:
    case adapted::PixelFormat::kYuv422:
        return {};
    }
    return {};
}

} // namespace

rclcpp::Time to_ros_stamp(time::Timestamp frame_stamp, adapted::TimestampSync sync, bool& zeroed) {
    // 「能不能当 Unix 纪元用」不在本层另写一份映射：直接取 §6.3 的唯一推导结果，
    // 从而保证 header.stamp 与 time_info().stamp_is_absolute_epoch 永远自洽。
    const adapted::TimeInfo info = adapted::make_time_info(sync);
    if (!info.stamp_is_absolute_epoch || frame_stamp.nanoseconds_since_epoch() == 0) {
        zeroed = true;
        return rclcpp::Time(0);
    }
    // 显式给出 RCL_SYSTEM_TIME：换算方向纳秒 → rclcpp::Time，不做秒/纳秒重采样。
    zeroed = false;
    return rclcpp::Time(static_cast<std::int64_t>(frame_stamp.nanoseconds_since_epoch()),
                        RCL_SYSTEM_TIME);
}

namespace {

/// @brief 把 `make_ros_source` 构造期的未知异常折成 `kInternal` 错误（不向外抛）。
Error construction_failure(const std::string& name, const char* what) noexcept {
    std::string message = "make_ros_source: failed to construct ros publisher for '" + name + "'";
    if (what != nullptr && what[0] != '\0') {
        message += ": ";
        message += what;
    }
    return make_error(ErrorCode::kInternal, std::move(message));
}

} // namespace

namespace detail {

Result<void> bind_ros_source(RosSource& source, const std::string& name) {
    return source.binding_.bind(name);
}

} // namespace detail

RosSource::RosSource(rclcpp::Node& node, std::string topic, const rclcpp::QoS& qos,
                     std::shared_ptr<adapted::Camera> device)
    // `binding_` 最后声明 → 最先析构：解绑时 `device_` 强引用仍在（见 ros.hpp）。
    // 构造期它的份额与 `device_` 指向同一次分配，析构时两者先后释放。
    : publisher_(node.create_publisher<sensor_msgs::msg::Image>(topic, qos)),
      logger_(node.get_logger()), topic_(std::move(topic)), name_(detail::describe_device(*device)),
      device_(std::move(device)),
      binding_(device_.get(), std::shared_ptr<const void>(device_, device_.get())) {
}

RosSource::~RosSource() = default;

Result<void> RosSource::read(adapted::FrameLease<adapted::ImageFrame>& out,
                             time::Duration timeout) {
    Result<void> result = device_->read(out, timeout);
    if (!result.ok()) {
        return result;
    }
    if (!out) {
        return result;
    }
    // §7：无法忠实表达的像素格式不发布。宁可让调用方拿到明确错误，也不能把一帧
    // 标注错误的图像发出去——订阅端无从察觉，只会看到花屏。
    if (encoding_of(out->pixel_format).empty()) {
        RCLCPP_ERROR_THROTTLE(logger_, steady_clock(), 5000,
                              "[exchange_ros] %s: 像素格式 %d 无对应 sensor_msgs encoding，"
                              "拒绝发布（请改用支持该格式的通道或转换后再接入）",
                              topic_.c_str(), static_cast<int>(out->pixel_format));
        return Result<void>::failure(make_error(
            ErrorCode::kUnsupportedFormat, "exchange_ros: 像素格式 " +
                                               std::string(adapted::to_string(out->pixel_format)) +
                                               " 无对应 sensor_msgs image encoding，拒绝发布"));
    }
    publish_frame(*out);
    return result;
}

void RosSource::publish_frame(const adapted::ImageFrame& frame) {
    // time_info() 只记同步状态，域与绝对性由 adapted::make_time_info() 唯一推导。
    sync_.store(frame.sync, std::memory_order_relaxed);

    bool zeroed = false;
    sensor_msgs::msg::Image message = to_image_msg(frame, zeroed);
    if (zeroed) {
        const std::uint64_t count = zeroed_stamp_count_.fetch_add(1, std::memory_order_relaxed) + 1;
        const auto sync_code = static_cast<int>(frame.sync);
        const auto raw_stamp = static_cast<long long>(frame.stamp.nanoseconds_since_epoch());
        // §7：不受支持的同步状态不得冒充 Unix 时间；只在首次记录，避免每帧刷屏。
        if (count == 1) {
            RCLCPP_DEBUG(logger_,
                         "[exchange_ros] %s: header.stamp 置零（sync=%d, stamp_ns=%lld）；"
                         "只有 kPtp/kGpsPps 帧可作为绝对时间发布",
                         topic_.c_str(), sync_code, raw_stamp);
        }
    }
    publisher_->publish(message);
}

sensor_msgs::msg::Image RosSource::to_image_msg(const adapted::ImageFrame& frame,
                                                bool& zeroed_stamp) const {
    sensor_msgs::msg::Image message;
    const rclcpp::Time stamp = to_ros_stamp(frame.stamp, frame.sync, zeroed_stamp);
    message.header.stamp = stamp;
    message.header.frame_id = std::string(frame.frame_id);
    message.height = frame.height;
    message.width = frame.width;
    message.is_bigendian = 0U;
    // 步长按 Adapted 约定是「每行字节数」，与 sensor_msgs::Image::step 同义。
    message.step = frame.stride;
    const std::string_view encoding = encoding_of(frame.pixel_format);
    if (encoding.empty()) {
        // 不可达：`read()` 已在发布前拦下未映射格式，这里只是让 `to_image_msg` 单独
        // 被调用时也有确定行为，而不是悄悄发一帧编码与载荷不符的消息。
        RCLCPP_ERROR_THROTTLE(logger_, steady_clock(), 5000,
                              "[exchange_ros] %s: 像素格式 %d 无对应 encoding，拒绝发布",
                              topic_.c_str(), static_cast<int>(frame.pixel_format));
        // 显式构造空消息：`return {}` 会命中 Image_ 的 explicit 绑定初始化构造函数，
        // GCC 告警「initializer list would use explicit constructor」，而本仓要求零告警。
        return sensor_msgs::msg::Image();
    }
    message.encoding = std::string(encoding);
    // §7：ros 通道必有一次深拷贝——帧池槽位在本方法返回后即可被设备复用。
    if (frame.data != nullptr && frame.size > 0) {
        message.data.assign(frame.data, frame.data + frame.size);
    }
    return message;
}

Result<std::unique_ptr<RosSource>> make_ros_source(rclcpp::Node& node, const std::string& topic,
                                                   const rclcpp::QoS& qos,
                                                   std::shared_ptr<adapted::Camera> device) {
    using SourceResult = Result<std::unique_ptr<RosSource>>;
    if (device == nullptr) {
        return SourceResult::failure(
            make_error(ErrorCode::kInvalidArgument, "make_ros_source: camera must not be null"));
    }
    const std::string name = detail::describe_device(*device);
    // 构造可能抛（话题名非法时 rclcpp 抛 `std::invalid_argument`，资源不足时抛
    // `std::runtime_error`）。README：公共 API 不抛异常——这里折成 Result 错误，
    // 并保留底层 `what()` 作为可诊断信息。构造先于绑定登记，因此失败路径根本
    // 没有碰过绑定表，不需要 catch-rethrow 之后再手工解绑。
    std::unique_ptr<RosSource> source;
    try {
        // 不能用 `make_unique`：它在 `std::unique_ptr` 的实现里执行 `new T(...)`，
        // 访问权属于标准库模板而非本工厂函数，friend 授权不生效。这里直接 `new`，
        // 构造发生在工厂的上下文里，friend 才有效。
        source = std::unique_ptr<RosSource>(new RosSource(node, topic, qos, std::move(device)));
    } catch (const std::exception& error) {
        return SourceResult::failure(construction_failure(name, error.what()));
    } catch (...) {
        return SourceResult::failure(construction_failure(name, "unknown exception"));
    }
    // 构造成功才登记绑定：失败路径不碰绑定表，自然不会有残余绑定需要清理。
    Result<void> bound = detail::bind_ros_source(*source, name);
    if (!bound.ok()) {
        return SourceResult::failure(bound.error());
    }
    return SourceResult(std::move(source));
}

} // namespace diesel::platform::exchange

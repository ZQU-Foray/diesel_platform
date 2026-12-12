#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// 公共头直接引用 ROS 消息与日志类型，因此 exchange_ros 的消费者必须通过
// `find_package(diesel_platform_exchange)` 拿到 rclcpp / sensor_msgs 的命名依赖。
#include "diesel/platform/adapted/camera.hpp"
#include "diesel/platform/adapted/frame.hpp"
#include "diesel/platform/adapted/frame_lease.hpp"
#include "diesel/platform/adapted/time_info.hpp"
#include "diesel/platform/exchange/binding.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace diesel::platform::exchange {

class RosSource;

/// @brief 前向声明：`RosSource` 的私有构造函数把本工厂列为 friend（定义见本文件末尾）。
Result<std::unique_ptr<RosSource>> make_ros_source(rclcpp::Node& node, const std::string& topic,
                                                   const rclcpp::QoS& qos,
                                                   std::shared_ptr<adapted::Camera> device);

namespace detail {

/**
 * @brief 登记已构造完成的 `RosSource` 的绑定条目。
 *
 * 唯一用途：`make_ros_source()` 构造成功后把条目归属交给 `RosSource` 的私有守卫。
 * 声明在类外而不是把守卫暴露成公共成员，是为了让「绑定 → 独占 → 析构解绑」
 * 这一套生命周期只有一对入口（`make_ros_source` / `~RosSource`）。
 */
Result<void> bind_ros_source(RosSource& source, const std::string& name);

} // namespace detail

/**
 * @brief `exchange_ros` 的发布通道。
 *
 * 与 `exchange_ipc` 共用 `Source` 契约，但交付物是一条 ROS 消息：
 * - **必有一次深拷贝**：帧池槽位 → 消息载荷；本节不允许零拷贝（契约 §7）；
 * - 时间只写 `header.stamp`，且**只接受绝对同步帧**：`sync ∈ {kPtp, kGpsPps}`
 *   时取 `rclcpp::Time(stamp.ns, RCL_SYSTEM_TIME)`；其余同步状态（含 `stamp` 为零的
 *   未同步帧）一律写 0，并在日志里记录一次；
 * - 换算方向：`time::Timestamp`（纳秒计数）→ `rclcpp::Time`，前者视为
 *   `kSystemWall`（Unix 纪元）纳秒；`kSteady` 域的 `receive_stamp` **不参与**换算，
 *   只进 `time_info()`。
 */
class RosSource : public Source<adapted::ImageFrame> {
  public:
    /**
     * @brief 析构即解绑：释放设备读权限并把设备强引用交还绑定表。
     *
     * `make_ros_source()` 成功登记了绑定条目，条目的归属随本对象一起走完生命周期。
     * 成员按**声明逆序**析构：`binding_` 声明在 `device_` 之后 → 先于 `device_`
     * 析构 → 解绑时设备强引用仍在，`unbind_device()` 拿到的是活对象地址，
     * 设备在解绑之后才回收。锁内析构由 `unbind_device()` 本身保证（条目在锁外
     * 析构），不依赖本处顺序。
     */
    ~RosSource() override;

    /**
     * @brief 读取一帧并发布。
     *
     * `out` 拿到设备给出的同一租约（与 ipc 一致，不做第二份拷贝）；消息载荷由本方法
     * 从该租约深拷贝一次。发布完成后 `out` 保留租约，调用方按帧池规则尽快释放。
     *
     * **编码契约**：帧的 `pixel_format` 若没有能如实描述的 `sensor_msgs` encoding
     * （目前是 10/12 位 Bayer 与 YUV422），本方法**不发布**并返回
     * `ErrorCode::kUnsupportedFormat`。这与 ipc 通道不同——ipc 透传原始载荷、不附
     * 编码名，所以不存在标错的可能；ros 消息强制携带编码名，标错即等于让订阅端按
     * 错误步长解读载荷，故只能拒绝。8 位 Mono/Bayer、RGB8、BGR8、Mono10/12 正常发布。
     *
     * @param out 成功时写入帧租约。
     * @param timeout 透传给 `Camera::read()`；超时返回 `ErrorCode::kTimeout`。
     * @return 像素格式无对应 encoding 时返回 `kUnsupportedFormat`（此时 `out` 可能
     *         已持有租约，调用方按帧池规则释放即可）。
     */
    Result<void> read(adapted::FrameLease<adapted::ImageFrame>& out,
                      time::Duration timeout) override;

    std::string_view name() const noexcept override {
        return name_;
    }

    /**
     * @brief 最近一次成功发布的帧的时钟域自述（契约 §6.3）。
     *
     * 与 `exchange_ipc` 返回同一类型 `adapted::TimeInfo`（基底唯一定义），
     * 由该帧的 `sync` 经 `adapted::make_time_info()` 推导；未发布过帧时返回默认值
     * `{kUnknown, kSteady, kUnknown, false}`。
     *
     * 与 `header.stamp` 自洽：`stamp_is_absolute_epoch == false` 的帧，
     * `header.stamp` 必为零（§7 不允许把非绝对时间当 Unix 纪元发布）。
     */
    adapted::TimeInfo time_info() const override {
        return adapted::make_time_info(sync_.load(std::memory_order_relaxed));
    }

    /// @brief 因同步状态不受支持而把 `header.stamp` 置零的次数。
    std::uint64_t zeroed_stamp_count() const noexcept {
        return zeroed_stamp_count_.load(std::memory_order_relaxed);
    }

    /**
     * @brief 把一帧转换为 `sensor_msgs::msg::Image`（深拷贝载荷）。
     *
     * `sensor_msgs/Image` 只承载编码名与原始字节，订阅端据编码名反推每像素字节数，
     * 因此**编码名必须与载荷布局严格一致**。无法忠实表达格式（目前是 10/12 位
     * Bayer 与 YUV422）时返回**空消息**，而不是拿 `mono8` 之类近似编码顶上——
     * 标错编码会让订阅端按错误步长解读真实载荷，画面损坏却没有任何错误信号。
     *
     * 实时路径（`read()`）已在发布前拦截这类格式并返回 `kUnsupportedFormat`，
     * 正常调用不会走到空消息分支；本方法保持自洽是为了单独调用时行为确定。
     *
     * @param frame 源帧（帧池槽位视图）。
     * @param zeroed_stamp 输出：本次是否因同步状态不受支持而把 stamp 置零。
     * @return 转换结果；`frame.pixel_format` 无对应 encoding 时返回空消息
     *         （`encoding` 与 `data` 皆空，可据此判定）。
     */
    sensor_msgs::msg::Image to_image_msg(const adapted::ImageFrame& frame,
                                         bool& zeroed_stamp) const;

  private:
    /**
     * @brief 构造发布通道。**私有**——唯一入口是 `make_ros_source()`。
     *
     * 单消费者契约由绑定表保证，而绑定表只在 `make_ros_source()` 里登记。构造函数
     * 一旦公开，调用方就能绕开工厂直接构造，同一 `Camera` 于是可以同时被一个
     * `RosSource` 和一个 ipc `Source` 持有、两边并发 `read()`——契约静默失效。
     * 因此这里用 `private` 收口，与 ipc 侧把 `PassthroughSource` 关在 `.cpp` 匿名
     * 命名空间里是同一套做法。
     *
     * @param node 发布者宿主节点；必须比本对象活得久（`RosSource` 析构后发布者才释放）。
     * @param topic 发布话题名（`sensor_msgs/msg/Image`）。
     * @param qos 发布 QoS；常用 `rclcpp::SensorDataQoS()`（BestEffort + KeepLast(5)，
     *            与 `sensor_msgs` 的传感器面约定一致）。
     * @param device 帧来源；`make_ros_source()` 已保证非空且未被其它 Source 绑定。
     */
    RosSource(rclcpp::Node& node, std::string topic, const rclcpp::QoS& qos,
              std::shared_ptr<adapted::Camera> device);

    /// @brief 只给 `detail::bind_ros_source()` 登记绑定条目。
    friend Result<void> detail::bind_ros_source(RosSource& source, const std::string& name);
    /// @brief 唯一构造入口：工厂需要拿到私有构造函数（见类注释）。
    friend Result<std::unique_ptr<RosSource>> make_ros_source(rclcpp::Node& node,
                                                              const std::string& topic,
                                                              const rclcpp::QoS& qos,
                                                              std::shared_ptr<adapted::Camera>);

    void publish_frame(const adapted::ImageFrame& frame);

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    rclcpp::Logger logger_;
    std::string topic_;
    std::string name_;
    std::shared_ptr<adapted::Camera> device_;
    /// @brief 绑定守卫。
    ///
    /// **必须声明在 `device_` 之后**：逆序析构时守卫先于 `device_` 析构，解绑那一刻
    /// 设备强引用仍在，`unbind_device()` 拿到的是活对象地址；之后才轮到 `device_`
    /// 释放。锁内析构已由 `unbind_device()` 承接（条目在锁外析构），与顺序无关。
    detail::BindingGuard binding_;
    /// @brief 最近一帧的同步状态；从未发布帧时保持 `kUnknown`（§6.3 未读到帧行）。
    ///
    /// `sync_` / `zeroed_stamp_count_` 声明在守卫之后、因而先于它析构：两者都是
    /// 平凡析构的原子量，先析构不产生任何副作用，也不影响上面的解绑契约。
    std::atomic<adapted::TimestampSync> sync_{adapted::TimestampSync::kUnknown};
    std::atomic<std::uint64_t> zeroed_stamp_count_{0};
};

/**
 * @brief 为相机创建 ROS 发布通道（`exchange_ros`）。
 *
 * @param node 发布者宿主节点，生命周期须覆盖返回的 `RosSource`。
 * @param topic 发布话题名。
 * @param qos 发布 QoS。
 * @param device 相机；已由其它 Source 绑定时返回 `kInvalidArgument`，
 *               message 含 `device already bound`（与 ipc 共享同一张绑定表）。
 * @return 成功时返回独占设备读权限的 `RosSource`，其析构（或 `reset()`）即解绑；
 *         `device` 为空：`kInvalidArgument`。
 *
 * @note 不抛异常（README「公共 API 不抛异常」）：底层发布者构造失败时返回
 *       `ErrorCode::kInternal`，`Error::message` 含失败原因，且不留下绑定。
 */
Result<std::unique_ptr<RosSource>> make_ros_source(rclcpp::Node& node, const std::string& topic,
                                                   const rclcpp::QoS& qos,
                                                   std::shared_ptr<adapted::Camera> device);

/**
 * @brief 时间换算的唯一入口：`stamp` → ROS header 时间（契约 §7 / §8）。
 *
 * @param frame_stamp 帧的 `stamp`（`kSystemWall` 纳秒；未同步帧为零）。
 * @param sync 帧的同步状态。
 * @param zeroed 输出：是否因同步状态不受支持而返回零。
 * @return 绝对同步帧返回 `rclcpp::Time(ns, RCL_SYSTEM_TIME)`；否则返回 `rclcpp::Time(0)`。
 *
 * @note 本函数**不读** `now()`：无绝对时间的帧在 ROS 侧就是零时间戳，不得伪造。
 */
rclcpp::Time to_ros_stamp(time::Timestamp frame_stamp, adapted::TimestampSync sync, bool& zeroed);

} // namespace diesel::platform::exchange

# 三层架构契约：Exchange / Hardware Adapted / Lower Driver

> 权威来源：[Issue #17](https://github.com/ZQU-Foray/diesel_platform/issues/17) §三–§五；
> 裁决留痕见 [decision.md](../decision.md) 2026-12-09 条。
> 本文件是**实现者的契约**：只写「必须满足什么」，不写「怎么实现」。

## 1. 分层与依赖方向

```text
  ┌────────────────────────┐   ┌────────────────────────┐
  │ diesel_platform_       │   │ diesel_platform_       │   Exchange Layer
  │ exchange_ros  (rclcpp) │   │ exchange_ipc (纯 C++)  │   包：diesel_platform_exchange
  └───────────┬────────────┘   └───────────┬────────────┘   两个 target
              └──────────────┬─────────────┘
                             v
  ┌──────────────────────────────────────────────────────┐
  │ diesel_platform::adapted  (target: diesel_platform_  │   Hardware Adapted Layer
  │ adapted，同包 core)  Device/Camera/Lidar · 码值翻译   │   包：diesel_platform_core
  └───────────────────────────┬──────────────────────────┘
                              v
  ┌──────────────────────────────────────────────────────┐
  │ driver_livox · driver_hikvision · link               │   Lower Driver Layer
  │ (SDK 句柄 / 取流 / 保活 / USB CDC 物理链路)          │
  └──────────────────────────────────────────────────────┘

  ── 基底（不属于任何一层，三层都可依赖）──
  time/ · adapted/frame.hpp · FrameLease · FramePool · container/ · param/ · config/ · result/
```

依赖方向**自上而下，禁止反向**。`.diesel-layer` 仍是 `layer: L1`，
`depends_on_layers: [X2]` 不变——本重构不改变本仓在算法结构中的层号。

## 2. 三层各自必须做的事

| 层 | 必须 | 绝对不得 |
|---|---|---|
| **Exchange** | 把统一标准数据交付给消费者；通道可插拔（ros / ipc 是同一接口的两个实现）；时间字段原样透传 | 出现设备生命周期控制（open/close/recover）；伪造时间戳；让两个消费者线程共享一个 `Device` |
| **Hardware Adapted** | 统一设备抽象、设备无关的字节流/帧读写接口、**厂商码 → `ErrorCode` 翻译**、时间语义对齐 | 出现 `rclcpp` / `sensor_msgs` / 任何 ROS 类型；出现厂商 SDK 类型；出现厂商头文件 |
| **Lower Driver** | 直接面向硬件：SDK 句柄、保活、网络自举、参数加载、USB CDC 串口与字节通道实现 | 依赖 Exchange；重复实现 Adapted 内已有的抽象 |
| **基底** | 时间、帧、租约、帧池、参数、配置、错误类型 | 依赖任何一层 |

## 3. 不可违反的既有语义（引自 Issue #17 §4.1）

| 契约 | 出处 | 对 Exchange 的含义 |
|---|---|---|
| 每个设备只允许**一个消费者线程**调用 `read()` | `adapted/camera.hpp`、`adapted/lidar.hpp` 类注释 | 端口层不得让两个消费者线程去抢同一个 `Device` |
| `FramePool` 单写单读 + 最新帧邮箱，慢消费者丢旧帧计 `dropped()` | `adapted/frame_pool.hpp` | 「一帧只有一个读者」；多消费者须各自持池 |
| `FrameLease` move-only，deleter 持帧池 `shared_ptr` | `adapted/frame_lease.hpp` | 端口层可放心持有租约 |
| 时间戳带 `TimestampSync`，绝对墙钟缺失时为零 | `adapted/frame.hpp` 的 `stamp` / `sync` | 端口层**不得伪造时间** |
| 三个时钟域只在同域内可比 | [time_and_clock.md](time_and_clock.md) | 端口层是唯一允许跨域换算的地方，且须写明方向 |

## 4. 命名与包结构（冻结）

**命名原则（不溯及既往）**：本次改名只动「语义确实变了」的名字。
`hal` 的语义已从「设备抽象」变为「Hardware Adapted」→ 改为 `adapted`；
`time` 的语义一直是「时间基底」，没有变 → 不动。

| 项 | 冻结值 |
|---|---|
| C++ 命名空间（Adapted） | `diesel::platform::adapted`（原 `diesel::platform::hal`，短路别名 `hal` **不再提供**） |
| 头文件路径（Adapted） | `diesel/platform/adapted/<file>.hpp`（原 `diesel/platform/hal/<file>.hpp`） |
| Adapted target | `diesel_platform_adapted`，`EXPORT_NAME adapted`，别名 `diesel_platform::adapted` |
| Lower Driver 目标 | `diesel_platform_link` / `diesel_platform::link`（**名称不变，位置改归属**） |
| Exchange 包 | `src/diesel_platform_exchange`，`package.xml` name 与目录名一致，`build_type=cmake` |
| Exchange 头文件 | `diesel/platform/exchange/<file>.hpp`，命名空间 `diesel::platform::exchange` |
| ros target | `diesel_platform_exchange_ros`，`EXPORT_NAME exchange_ros`，别名 `diesel_platform::exchange_ros` |
| ipc target | `diesel_platform_exchange_ipc`，`EXPORT_NAME exchange_ipc`，别名 `diesel_platform::exchange_ipc` |
| ROS 开关 | `-DDIESEL_PLATFORM_WITH_ROS=OFF`（默认 OFF）；ON 时 ros target 才存在 |

`tree.md` 的角色词表相应扩为：`core` `adapted` `net` `link` `driver_<vendor>` `exchange_ros`
`exchange_ipc` `ros` `bringup`。`hal` 从词表移除（该词在本仓已无独立语义）。

## 5. 基底与各层的边界（写死在契约里，避免再次被塞进某一层）

| 基底实体 | 文件（重构后路径） | 为何不属于任何一层 |
|---|---|---|
| `time::Timestamp` / `Duration` / `Clock` / `ClockDomain` | `include/diesel/platform/time/*`（**路径不动**，命名空间 `diesel::platform::time` 不动） | Lower Driver 打时间戳、Adapted 校验同域、Exchange 透传 |
| `FrameLease<T>` | `include/diesel/platform/adapted/frame_lease.hpp` | 是 Adapted 的返回值、Exchange 的交付物、驱动写帧时的结束态 |
| `FramePool<T>` | `include/diesel/platform/adapted/frame_pool.hpp` | Lower Driver 的取流线程是写入者，Exchange 的 `ipc` 是读取者 |
| `ImageFrame` / `PointCloudFrame` / `ImuSample` / `TimestampSync` | `include/diesel/platform/adapted/frame.hpp` · `types.hpp` | 三层的公共数据形状 |

> 说明：上述文件**物理上仍在 `diesel_platform_core` 包里**（不新开基底包），
> 只是语义上被声明为「基底」。新开包会让 `find_package` 链多一跳，
> 收益仅名字好看，与 2026-10-18 条对 `net` 的取舍同理由。
> `time/` 是唯一**既不搬家也不改命名空间**的目录：它是 L1 core 的既有公共 API，
> 被 13 个驱动文件按名字引用，挪动只增加改名半径、不增加任何语义。

## 6. `exchange_ipc` 的冻结语义

### 6.1 Source 与 Device 一一对应

```cpp
namespace diesel::platform::exchange {

/// 连接失败原因，与 ErrorCode 一一对应（kInvalidArgument 用于「同一 Device 已被绑定」）。
Result<std::unique_ptr<Source<adapted::Camera>>> make_source(
    std::shared_ptr<adapted::Camera> device);
Result<std::unique_ptr<Source<adapted::Lidar>>> make_source(
    std::shared_ptr<adapted::Lidar> device);

template <typename FrameT>
class Source {
  public:
    virtual Result<void> read(FrameLease<FrameT>& out, time::Duration timeout) = 0;
    virtual ~Source() = default;
};
}
```

| 行为 | 冻结要求 |
|---|---|
| 解绑守卫的归属 | 绑定/解绑由 `detail::BindingGuard`（`exchange/binding.hpp`，包内公共头）承担：`ipc` 与 `ros` 的实现对象各持一个**成员**守卫，守卫声明在所有需解绑释放的强引用成员之后（先解绑、后放强引用）。注册表锁内不会析构设备，这一点由 `unbind_device()` **本身**保证——它在互斥锁内只把条目摘出、在锁外析构，因此无论谁持有最后一份强引用、调用方是否持有守卫，`~Device` 都不在锁内；`release()` 的两步次序（先 `unbind_device()` 再 `keep_alive_.reset()`）现在只用于保证设备在解绑**之后**才回收。锁内安全**与成员声明顺序无关**；成员顺序写错不会破坏该安全性，但会让设备强引用先于解绑释放（2026-12-10 变异实测：整包运行段错误）。两个通道共用同一份实现，禁止在派生类里另写一遍解绑逻辑 |
| 第一个 `Source` | 构造成功 |
| 同一 `Device` 上的第二个 `Source` | **必须**返回 `ErrorCode::kInvalidArgument`，`Error::message` 含 `device already bound`（gtest 断言子串） |
| 第一个 `Source` 析构后 | **必须**解绑；同一 `Device` 可再次构造新的 `Source`（2026-12-10 前 ros 通道漏了这一步，见 [decision.md](../decision.md)「2026-12-10 PR #18 审计修复」） |
| 构造入口唯一性 | **必须**只有工厂一个入口：`RosSource` 的构造函数是 `private`（`friend make_ros_source`），ipc 侧的实现类关在 `.cpp` 匿名命名空间里。**公开构造函数即等于允许绕过绑定表**，同一 `Device` 会被两个 `Source` 并发持有而契约静默失效（2026-12-10 由评审 `hxsdds` 发现，`RosSource` 当时是 public）。守护方式是编译期断言 `!std::is_constructible_v<RosSource, …>`，改成 public 会直接编译失败 |
| `read()` 成功 | 转调 `Camera::read()` / `Lidar::read()`，**不做任何拷贝**；返回值是同一 `FrameLease`（载荷指针逐字节相同） |
| `read()` 失败 | 原样透传 `Error`（含 `vendor_code`），不重映射错误码 |
| 时间字段 | `stamp` / `receive_stamp` / `device_time_ns` / `sync` / `device_tick_frequency_hz` 原样透传，**不得清零或重写** |
| 像素格式 → `encoding` | **编码名必须与载荷布局一致**。`sensor_msgs/Image` 只承载编码名与原始字节，订阅端据编码名反推每像素字节数，因此标错编码等于让订阅端按错误步长读载荷，画面损坏却无任何错误信号。无对应 encoding 的格式（10/12 位 Bayer、YUV422）**必须拒绝发布**并返回 `kUnsupportedFormat`，不得用 `mono8` 等近似编码顶上（2026-12-10 由评审 `hxsdds` 发现，当时退化为 `mono8`；`to_image_msg` 对这类格式返回空消息） |

### 6.2 零拷贝

`exchange_ipc` 交出的是 `FrameLease`，`data` / `points` 指针指向 `FramePool` 槽位缓冲，
与直接调 `Device::read()` 得到的地址**相同**（gtest 断言 `lease->data == direct->data`）。

### 6.3 `time_info()`：时钟域的自述（验收 #3 的载体）

Issue #17 §五 验收 #3 要求「`time_info()` 明示哪些字段来自哪个时钟域、`sync` 取何值」。
此处冻结该接口的形状与语义；**两个通道都必须提供**。

```cpp
namespace diesel::platform::adapted {

/// 帧内各时间字段所属的时钟域，供调用方判断能否用于跨进程/跨机时间对齐。
/// **唯一定义**；exchange 侧一律引用本类型，不得另立同名 struct。
struct TimeInfo {
    TimeDomain stamp_domain = TimeDomain::kUnknown;        ///< FrameT::stamp 的时钟域
    TimeDomain receive_stamp_domain = TimeDomain::kSteady; ///< FrameT::receive_stamp 的时钟域
    TimestampSync sync = TimestampSync::kUnknown;          ///< 本帧同步状态，原样来自设备
    bool stamp_is_absolute_epoch = false;                  ///< stamp 是否可直接当作 Unix 纪元时间
};

/// 由 sync 推出其余三个字段（§6.3 映射表的唯一实现）。
constexpr TimeInfo make_time_info(TimestampSync sync) noexcept;
}

namespace diesel::platform::exchange {

template <typename FrameT>
class Source {
  public:
    virtual Result<void> read(FrameLease<FrameT>& out, time::Duration timeout) = 0;
    /// 返回本 Source 最近一帧的时钟域自述；未读到帧时返回默认值（见下表）。
    virtual adapted::TimeInfo time_info() const = 0;
    virtual ~Source() = default;
};
}
```

**归属冻结**：`TimeInfo` / `TimeDomain` / `make_time_info` 属于**基底概念**（§5），
物理落在 `exchange` 下方的 `adapted` 包里，唯一定义于
`src/diesel_platform_core/include/diesel/platform/adapted/time_info.hpp`。
`exchange_ipc` 与 `exchange_ros` **都只能引用** `adapted::TimeInfo`：
不得在 `exchange` 命名空间里另定义一个同名 struct（会造成两个布局相似但不互通的结构），
也不得用 `using` 别名把它伪装成本包类型。
理由：`TimeInfo` 描述的是**驱动的帧**，不是通道的帧；把它放在 exchange 会让 ipc 与 ros 各自
复制一份，正是本轮要消灭的重复。

| 字段 | 冻结要求 |
|---|---|
| `stamp_domain` | 按 `FrameT::sync` 推导，**逐值**为：`kPtp` → `kPtp`（绝对）；`kGpsPps` → `kGpsPps`（绝对）；`kHostReceive` → **`kHostReceive`**；`kDeviceCalibrated` / `kPps` / `kNoSync` → `kDevice`（相对，单调不绝对）；`kUnknown` → `kUnknown` |
| `receive_stamp_domain` | **恒为 `kSteady`**。`receive_stamp` 来自 `std::chrono::steady_clock`，**不得**与 `stamp` 相减，也不得进入 ROS `header` |
| `sync` | 原样透传设备给出的 `TimestampSync`，**不推断、不升级** |
| `stamp_is_absolute_epoch` | **仅当** `sync ∈ {kPtp, kGpsPps}` 时为 `true`；其余一律 `false`（与 §8「无同步帧 stamp 为零」一致） |
| 未读到帧 | 返回 `{kUnknown, kSteady, kUnknown, false}`，不抛异常、不阻塞 |

**`kHostReceive` 单列一句**：`sync = kHostReceive` 的帧，其 `stamp` 记录的是**主机收到该帧的时刻**，
不是设备侧时间，也不保证与设备时间同一域。因此它映射到独立的 `kHostReceive` 域，
**不得归入 `kDevice`**——归入 `kDevice` 会诱使调用方把主机时刻当成设备时刻做跨机对齐。
`kPps` 不同：PPS 边沿来自设备侧的秒脉冲，`stamp` 仍是设备时间轴上的值，只是没有绝对纪元，
故归 `kDevice` 并对 `stamp_is_absolute_epoch` 置 `false`。

**时钟域枚举**（新增，落在 `adapted/time_info.hpp`，与本表的映射函数同文件，属基底概念）：

```cpp
enum class TimeDomain { kUnknown, kSteady, kDevice, kPtp, kGpsPps, kHostReceive };
```

**验收 #3 的证据形态**：上述四行每条至少一条 gtest 用例，用例名须能读出被验证的字段
（如 `TimeInfoTest.PtpStampIsAbsoluteEpoch`、`TimeInfoTest.SteadyReceiveStampNeverEntersHeader`）；
`exchange_ros` 侧另需一条断言 `header.stamp` 与 `time_info().stamp_is_absolute_epoch`
自洽（`false` 时 `header.stamp` 必须为 0）。

## 7. `exchange_ros` 的冻结语义

| 行为 | 冻结要求 |
|---|---|
| 依赖 | `rclcpp` + `sensor_msgs`；**只允许本 target 依赖它们** |
| 拷贝 | **必有一次深拷贝**：SDK 缓冲 → 帧池槽位 → 消息载荷 |
| 时间 | `stamp` 走 `rclcpp::Time(stamp.ns, RCL_SYSTEM_TIME)`；`sync != kPtp/kGpsPps` 时**不得**把 `stamp` 当 Unix 纪元使用，必须置零并在日志中记录一次 |
| 跨域换算 | 本层是唯一允许做「`kSteady` → ROS 时间」换算的地方，换算方向必须写进 Doxygen |
| `rclcpp` 渗透 | Adapted / Lower Driver 的 `CMakeLists.txt` 与源码**不得**出现 `rclcpp` / `sensor_msgs`（CI 与 verifier 双重 grep） |
| 链接写法 | 必须 `ament_target_dependencies(<target> rclcpp sensor_msgs)` 或 `target_link_libraries(... rclcpp::rclcpp ...)`；**禁止**裸库名被写进导出文件（与 yaml-cpp 同一坑） |

## 8. 时间语义对照（验收标准 3 的文档化断言）

一帧数据在两层的表达必须可对照：

| 字段 | `exchange_ipc` | `exchange_ros` | 断言 |
|---|---|---|---|
| `stamp` | 原样（`rclcpp::Time(ns, RCL_SYSTEM_TIME)` 对应值） | 同左，**逐纳秒相等** | `msg.header.stamp == ipc lease->stamp` |
| `sync` | 原样枚举 | 不进消息，进 `time_info()` 或旁路诊断 | 同源同值 |
| `receive_stamp` | 原样 | 不进 `header`（避免混域） | 文档记录取舍 |
| 无绝对同步帧 | `stamp` 为零 | `header.stamp` 为零，不取 `now()` | 断言 `stamp.nanoseconds() == 0` |

> 「看起来差不多」不是验收。以上每条都要有 gtest 或 verifier 的原文输出。

## 9. 本期明确不做（引自 Issue #17 §六）

- 跨进程共享内存（iceoryx / 自建 shm ring）——`exchange_ipc` 只做进程内直通；
- 在 Adapted / core 内引入 `rclcpp`；
- 让下游算法包直接链接厂商驱动包；
- 用 ROS 2 intra-process 通信替代帧池；
- 重构执行器 / 底盘 / 云台抽象（只要求接口**可**扩展）。

## 10. 验收标准与证据要求（Issue #17 §五 逐条）

| # | 判据 | 谁给证据 | 合格标准 |
|---|---|---|---|
| 1 | 脱 ROS 构建 | verifier | 在 `env -u ROS_*` 且 `CMAKE_PREFIX_PATH` 不含 ROS 的 shell 里，`exchange_ipc` 及其依赖链 `cmake --build` + `ctest` 全绿，且 `ctest` 输出的用例数 > 0 |
| 2 | 出口等价性 | exchange-dev 实现 + verifier 复跑 | Fake 设备经 `Source` 与直调 `read()` 逐字段相等：`sequence` / `sync` / `frame_id` / 载荷字节 / `stamp`；gtest 用例名可读。**等价性的参照物是注入时已知的模板帧，不是「两次调用恰好一致」**——模板逐字段逐字节可比，后者只能证明两次调用相同，证明不了 `Source` 没加料 |
| 3 | 时间语义不漂移 | 文档化断言 + verifier | 本文件 §8 表格每条都有 gtest 或原文输出 |
| 4 | 单消费者契约 | exchange-dev | **三条都要过**：①第二个 `Source` 返回 `kInvalidArgument`；②第一个 `Source` 析构后同一设备可再次绑定（只验①会让「永远不解绑」的实现在这条判据下全绿，2026-12-10 的 `RosSource` 就是这样漏掉的）；③**构造入口唯一**——实现类的构造函数不得公开（编译期 `is_constructible` 断言），否则可绕过绑定表直接构造 |
| 5 | 可插拔可测 | verifier | 用一个非 SDK 的 Fake Lower Driver（假字节通道）验证「加新链路不改 Adapted / Exchange」 |
| 6 | 不回归 | verifier | core / exchange / livox / hikvision **四包** ctest 计数不低于基线（只升不降）；`.diesel-layer` 未变；grep 证明 `rclcpp` 未向下渗透 |

**基线计数（2026-12-10，Release，无 ROS 环境）**：core **332**（330 通过 / 2 自检 skip）·
exchange **25**（`WITH_ROS=OFF`）· hikvision 108 · livox 59；四包 ctest 日志中 `/opt/ros` 出现 0 次。

基线演进（地板只升不降，任何一次改动使任一包计数低于下表末行即判验收 #6 fail）：

| 时点 | core | exchange | 来源 |
|---|---|---|---|
| 契约冻结（种子） | 308 | — | 合同签署时本机实跑 |
| 厂商码上移后 | 324 | 11 | `69cf39e` +11 映射单测、`5e612a3` +3 对账 |
| `time_info` 落地后 | 333 | 21 | `df10934` +9 `TimeInfoTest`、`b548fa9` +10 ipc/ros 用例 |
| 2026-12-10 审计修复后 | 332 | 25 | `f354410` −1（删除零调用的 `PacketKindClassification` 死代码用例）、`959bb15` +4 解绑/异常安全用例 |

> **编号下限是独立于包计数的另一条轴**：上述计数只覆盖 core 与 exchange。livox 恒为 59、
> hikvision 恒为 108，是**只升不降的下限**，并非它们的实测上限——`7380388` 只动了常量引用与
> `static_assert`，未增删用例，因此两个驱动的计数在本轮不变。任何使 livox < 59 或 hikvision < 108
> 的改动同样判验收 #6 fail。

> 2 个自检 skip 的用例**按名字**认，不按 CTest 序号认（序号随用例增删漂移）：
> `RoboLinkHostLink.HandshakeStatusControlAndTimeout` 与
> `RoboLinkHostLink.InvalidSnapshotReturnsFalseInsteadOfThrowing`。
>
> 基线验证的**方法**同样冻结：须在 `bwrap --dev-bind / / --tmpfs /opt/ros` 这类
> **文件系统层面**遮蔽 `/opt/ros` 的环境里跑，而不仅是 `env -u` 剥离环境变量——
> 剥离变量不等于机器上没有 ROS，只有遮蔽后仍全绿才证明得了「脱 ROS 构建」。
> 结论表述必须同时写明「本机确有 `/opt/ros/humble`，此处只证明剥离后全绿且无泄漏」。

## 11. 代价与已知风险

- 命名空间 `hal` → `adapted` 推翻 decision.md 2026-10-18 的「命名空间刻意不动」，
  两个已实机验证的驱动（Livox Mid-360s、Hikvision MV-CS004-10GC）必须重新编译并复验；
- 本机（2026-12-09）没有 MVS SDK 与 Livox SDK2，**真实 SDK 构建与 HIL 本轮无法复跑**，
  只能给出 stub/mock 全绿的证据——这是一条必须在现场补的欠账，不因「stub 全绿」而销账；
- `exchange_ros` 的深拷贝使其不可能零拷贝，任何「Exchange 层零拷贝」的表述都是错的。
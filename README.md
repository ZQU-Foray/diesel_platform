# diesel_platform

> **L1** · owner 角色：平台

L1 平台基础 + L2 下行 Hardware Adapted + Exchange 层

零业务语义，被所有层依赖，**最稳定**。

---

## 快速开始

> 当前已落地 L1 的时间/时钟、参数系统与通用错误码，以及 L2 **Hardware Adapted**（`diesel_platform_core` 包，**不依赖 ROS**），
> 以及 **Exchange 层**包 `diesel_platform_exchange`（`exchange_ipc` 恒存在，`exchange_ros` 需 `-DDIESEL_PLATFORM_WITH_ROS=ON`）。
> ROS 适配层正在按计划落地。
> `link` target 的 USB CDC 原始字节通道、候选 RoboLink 编解码与主机链路已离线全绿，
> 但**未与 MCU 固件联调**，见下文 [link（候选协议）](#已实现但未经实机验收linkusb-cdc--候选-robolink)。

### 仅构建核心库（无需 ROS）

依赖：CMake ≥ 3.16、C++17 编译器、yaml-cpp；测试另需 GTest。

```bash
cmake -S src/diesel_platform_core -B ~/.cache/diesel-platform-build/platform \
      -DCMAKE_BUILD_TYPE=Release
cmake --build ~/.cache/diesel-platform-build/platform -j"$(nproc)"
ctest --test-dir ~/.cache/diesel-platform-build/platform --output-on-failure
```

> ⚠️ 本仓位于 SMB 共享盘，构建目录必须放本地盘（共享盘不支持符号链接）。
> 这是 `diesel_ws` 元仓构建约定的同一条纪律。

### 构建 Livox 驱动（可选）

驱动包默认 **不依赖 SDK**，用 stub 构建并跑 mock 测试：

```bash
cmake -S src/diesel_platform_driver_livox -B ~/.cache/diesel-platform-build/livox \
      -DCMAKE_PREFIX_PATH="$HOME/.cache/diesel-platform-prefix" \
      -DDIESEL_BUILD_DRIVER_LIVOX=OFF
cmake --build ~/.cache/diesel-platform-build/livox -j"$(nproc)"
ctest --test-dir ~/.cache/diesel-platform-build/livox --output-on-failure
```

真实硬件构建需先把 Livox SDK2 安装到私有前缀（推荐由
`diesel_ws/scripts/build_livox_sdk2.sh` 完成），再打开开关：

```bash
cmake -S src/diesel_platform_driver_livox -B ~/.cache/diesel-platform-build/livox-on \
      -DCMAKE_PREFIX_PATH="$HOME/.cache/diesel-platform-prefix" \
      -DDIESEL_BUILD_DRIVER_LIVOX=ON \
      -DDIESEL_LIVOX_SDK_PROVIDER=PREBUILT \
      -DLIVOX_SDK2_ROOT="$HOME/.cache/diesel-platform-prefix/livox-sdk2" \
      -DDIESEL_LIVOX_BUILD_TOOLS=ON
```

- `DIESEL_LIVOX_SDK_PROVIDER=SYSTEM`：从系统路径 / `CMAKE_PREFIX_PATH` 查找；
- `PREBUILT`：只接受 `LIVOX_SDK2_ROOT` 前缀下的 SDK；
- 安装后的 target 导出 `DIESEL_DRIVER_LIVOX_HAS_SDK=0/1`，下游用
  `#if DIESEL_DRIVER_LIVOX_HAS_SDK` 判断能力；
- `DIESEL_LIVOX_BUILD_TOOLS=ON` 构建 `diesel_livox_dump`，可写 PCD 与俯视 PPM，
  也可用 `--stream` 把点云逐点流式写到 stdout，用于手动查看与管道消费。

详见 [驱动部署](docs/driver_deployment.md) 与
[手动测试](docs/driver_livox.md#12-手动测试与点云查看)。

### 在 ROS 2 工作空间中构建

```bash
# 1. 拉取（仓齐备后改为从元仓 diesel_ws 一键拉取）
git clone git@github.com:ZQU-Foray/diesel_platform.git
cd diesel_platform

# 2. 依赖安装
rosdep install -y -r --from-paths . --ignore-src --rosdistro humble

# 3. 构建
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 4. 测试
colcon test --event-handlers console_direct+

# 5. 运行
# （待装配根就绪后补充）
```

## 依赖

| 类型 | 依赖 |
|---|---|
| **自研仓** | `diesel_interfaces`（X2 接口契约层） |
| **第三方** | yaml-cpp（参数热加载）· GTest（仅测试）· Eigen3 · ROS 2 Humble · zlib（manifest ZIP 解压，hikvision 驱动必需）· libusb-1.0（USB3 原生控制通道，可选）· Livox SDK2（可选，驱动编译开关）· Hikvision MVS（可选，驱动编译开关） |

> USB3 原生控制通道的两项系统依赖：`zlib1g-dev`（rosdep key `zlib`；`find_package(ZLIB)`
> 在 hikvision 驱动里是无条件依赖，缺失时 configure 直接失败）与 `libusb-1.0-0-dev`
> （rosdep key `libusb-1.0-dev`；pkg-config 可见时 `DIESEL_HIKVISION_NATIVE_USB3=AUTO`
> 自动开启，原生通道不需要 MVS SDK）。

## 接口

> 本仓是 **C++ 库**，不是 ROS 节点。这里的「接口」指**公共 C++ API**；
> `diesel_platform_core` 包的 core target 不直接定义 ROS 话题/服务。需要跨进程的契约由
> `diesel_interfaces`（X2）定义；后续 ROS 适配层落地后再在本节补充话题/参数清单。
>
> 未冻结的接口只描述**契约方向**，不承诺具体签名。

### 已实现：L1 公共 API

| 头文件 | 命名空间 | 公共类型 / 函数 | 契约 |
|---|---|---|---|
| `diesel/platform/time/time.hpp` | `diesel::platform::time` | `Duration` · `Timestamp` · `Clock` · `ClockDomain` · `SystemClock` · `SteadyClock` · `ManualClock` | 纳秒精度；时间点只在同一时钟域内比较；仿真时钟未就绪时 `now()` 为零且 `is_ready() == false` |
| `diesel/platform/param/param.hpp` | `diesel::platform::param` | `ParamType` · `ParamValue` · `ParamSpec` · `ParamSchema` · `ParamSnapshot` · `ParamStore` · `ParamSource` · `MapParamSource` · `YamlFileParamSource` · `ParamManager` · `ParamResult` / `ParamError` | 类型化 schema + 校验 + 热加载；读路径为不可变快照，写路径在非实时线程整批原子生效 |
| `diesel/platform/result/result.hpp` | `diesel::platform` | `ErrorCode` · `Error` · `Result<T>` · `Result<void>` | 公共 API 不抛异常；驱动原始错误码保存在 `Error::vendor_code` |
| `diesel/platform/container/spsc_queue.hpp` | `diesel::platform::container` | `SpscQueue<T>` | 有界、无锁、单生产者/单消费者；满时 `try_push` 返回 false 并累计 `dropped()` |
| `diesel/platform/config/config.hpp` | `diesel::platform::config` | `ConfigDocument` · `ConfigResolver` · `ConfigSnapshot` · `ConfigExporter` · `ConfigTool` · `MapEnvProvider` | 分层 YAML、include、`${ENV}`、`DIESEL_<PARAM>` 覆盖、provenance；复用 `param` 做校验 |
| `diesel/platform/adapted/adapted.hpp` | `diesel::platform::adapted` | `Device` · `Camera` · `Lidar` · `ImageFrame` · `PointCloudFrame` · `ImuSample` · `FrameLease` · `FramePool` · `CameraConfig` / `LidarConfig` | 单写单读、最新帧邮箱；SDK 边界一次拷贝，租约之后零拷贝；时间戳带 `TimestampSync` |
| `diesel/platform/adapted/config_binder.hpp` | `diesel::platform::adapted` | `make_camera_param_schema` · `make_lidar_param_schema` · `bind_camera_config` · `bind_lidar_config` | 复用 `param` schema；跨字段校验（transport/serial/trigger）；不探测设备能力 |

**时钟域与时间源**（详见 [设计](docs/time_and_clock.md)）：

| 域 | 实现 | 用途 |
|---|---|---|
| `kSystemWall` | `SystemClock` | 消息时间戳、与外部系统对时 |
| `kSteady` | `SteadyClock` | 间隔测量、实时循环、**急停/看门狗** |
| `kSimulated` | `ManualClock` | `use_sim_time=true`、回放、单测 |

### 规划中：L1 模块

> 以下为方向性接口，落地时在本节替换为具体头文件与类型。

| 模块 | 预期接口形态 | 状态 |
|---|---|---|
| 数学/几何/滤波 | 无 ROS 的纯函数与类：EKF、PID、坐标变换 | 未开始 |
| 数据结构 | `SpscQueue<T>`（Adapted 前置）、`LockFreeQueue<T>`、`ThreadPool` | 进行中 |
| 日志/录制/回放 | X4 底座：日志、录制、回放接口 | 未开始 |
| 状态编码器 | 纯函数，训练与部署共用 | 未开始 |

### 已实现但未经实机验收：`link`（USB CDC + 候选 RoboLink）

> **协议未冻结。** 帧格式与消息表以 `diesel_interfaces` 最终契约和电控逐字节对账为准；
> 现有实现只供离线测试与 Draft PR 评审，**不得据此驱动云台或发射机构**。

| 头文件 | 命名空间 | 公共类型 / 函数 | 契约 |
|---|---|---|---|
| `diesel/platform/link/usb_cdc_port.hpp` | `diesel::platform::link` | `UsbCdcPort` | 只管理设备路径与文件描述符：`open` / `close` / 重开 + 原始字节读写，不解释协议帧 |
| `diesel/platform/link/robolink_crc.hpp` | `diesel::platform::link` | `crc32_iso_hdlc` | CRC-32/ISO-HDLC（标准校验值 `0xCBF43926`） |
| `diesel/platform/link/robolink_frame.hpp` · `robolink_frame_parser.hpp` | `diesel::platform::link` | `make_keepalive_frame` · `RoboLinkFrameParser` | 零槽保活组帧；字节流按 Magic + 头字段 + 长度 + CRC 切帧，坏头从魔数第二字节重扫，CRC 失败丢该帧 |
| `diesel/platform/link/robolink_codec.hpp` | `diesel::platform::link` | `encode_frame` / `decode_frame` · `encode_/decode_single_slot_frame` · `RoboLinkSlot` · `ControlSnapshot` · `SystemStatus` · `SystemDiagnostics` · `GimbalAttitude` · `Hello` / `HelloAck` / `Ack` / `ErrorMessage` | 显式小端序列化，零槽/单槽/多槽三类帧与八类载荷；不依赖 `diesel_auto_aim` 内部类型 |
| `diesel/platform/link/robolink_byte_channel.hpp` | `diesel::platform::link` | `RoboLinkByteChannel` | 只衔接设备与帧层：保留一帧待发送并处理部分写入，不做业务调度 |
| `diesel/platform/link/robolink_host_link.hpp` | `diesel::platform::link` | `RoboLinkHostLink` · `HostLinkState` · `ReceivedGimbalAttitude` | 主机侧 `step(now_ms)` 非阻塞状态机：HELLO 握手、心跳、状态/姿态回读、500 ms 超时断开、设备重开与控制排队 |

语义要点：

- 线上角度统一 **rad**（不再做 rad→deg 适配）；`0x30 GIMBAL_ATTITUDE` 为 36 B，含采样时刻、
  云台系到世界系 `w,x,y,z` 四元数、角速度、IMU 状态与有效位；
- `ReceivedGimbalAttitude` 同时保留 MCU 帧头时间（`frame_timestamp_us`）与本机接收时刻
  （`received_at_ms`）——两者属不同钟域，平台层**不相减**、不做坐标变换与时间插值；
- `SYSTEM_STATUS` 未知安全状态按 v0.2 §4.6 降级为控制失联；
- **链路状态与控制生效回读分开**：`HELLO_ACK` 通过后进 `Ready`，收到第一帧合法 `SYSTEM_STATUS`
  即进 `Active`（§5.1「首次有效控制或状态帧收发」），**不看 `safety_state`**；下位机在收到
  第一份控制快照之前报 `safety_state=0`，主机若等它等于 1 才进 `Active`、进了 `Active`
  才发快照，两边会互相等死（2027-01-01 电控联调反馈）。`safety_state` 与
  `last_rx/accepted/applied_control_seq` 只用来判断 PC 控制有没有生效。
- 控制安全闸默认关闭；`set_control_enabled(true)` 在 Debug / Release 都可放行（2027-01-01 起，
  之前 Release 下被编译为空实现）。放行后是否下发、何时归零由上层（桥接节点）负责。
- HELLO 的 `capabilities` 声明 `CONTROL_SNAPSHOT`（位 32），与 §4.1「位 n ⇔ Type n」一致；
  下位机当前不检查这一位。
- 排队成功 ≠ 电控接受或执行；本层无装配根可执行程序，未接入真实控制路径。

论证与对账记录：[docs/robolink_protocol_review.md](docs/robolink_protocol_review.md)。

### L2 下行：Hardware Adapted / Lower Driver / Exchange

> 三层划分与依赖方向见 [docs/architecture_layers.md](docs/architecture_layers.md)；
> Adapted 的生命周期、帧池与零拷贝见 [docs/hal_architecture.md](docs/hal_architecture.md)。
> 依赖倒置：抽象在本仓，具体驱动放本仓之下的插件目录；Adapted 层不得出现 ROS 类型。

| 层 | 抽象接口 | 职责 | 契约要点 | 状态 |
|---|---|---|---|---|
| Hardware Adapted | 设备生命周期 | `open` / `close` / `recover` | `ERROR` 态尽量自修复；状态可查询 | **接口已实现** |
| Hardware Adapted | 传感器 | 激光 · IMU · 相机 | 只暴露类型化数据读取接口，不暴露厂商 SDK 类型；厂商码 → `ErrorCode` 翻译在本层 | **接口与帧池已实现**；驱动进行中 |
| Hardware Adapted | 执行器 | 底盘 · 云台 · 发射机构 | 指令 + 安全状态；内置超时归零 | 未开始 |
| Lower Driver | 物理链路（`link`） | 串口 · CAN · USB | 字节流/帧读写，设备无关；`link` 与两个厂商驱动同层，**不属于 Adapted** | **USB CDC 字节通道已实现**（`link/usb_cdc_port.hpp`，无硬件测试）；串口/CAN 未开始 |
| Exchange | 交付端口 | `exchange_ipc`（零拷贝直通）/ `exchange_ros`（发布） | 通道可插拔、时间字段原样透传；**ros 通道必有一次深拷贝** | **通道现状**：`exchange_ipc` 已提供 `Image` 与 `PointCloudFrame` 两种通道；`exchange_ros` **仅实现 `sensor_msgs/Image`，`PointCloud2` 尚未实现**（`point_lio` / `diesel_localization` 依赖它）；`exchange_ros` 需 `-DDIESEL_PLATFORM_WITH_ROS=ON` |

### 驱动包

| 包 | 接口 | 状态 |
|---|---|---|
| `diesel_platform_driver_livox` | `diesel::platform::driver::livox::make_lidar(const adapted::LidarConfig&)` | **代码、mock 测试与实机 HIL 已完成**（Mid-360s） |
| `diesel_platform_driver_hikvision` | `diesel::platform::driver::hikvision::make_camera(const adapted::CameraConfig&)` | **代码、mock 测试与实机 HIL 已完成**（MV-CS004-10GC；USB3 控制通道另在 MV-CS016-10UC 上以原生后端验证），见 [接入与封装方案](docs/driver_hikvision.md) |

Livox 驱动特性：

- Livox SDK2 进程级单例 + 引用计数，多雷达按 handle 路由；
- 同时支持 Mid-360（dev_type 9）与 Mid-360s（dev_type 35）；
- SDK 回调只做长度校验、时间戳与一次拷贝，解析/组帧在独立线程；
- 支持高精度/低精度/球坐标点云与 IMU；双回波 `0x11` 显式返回 `kUnsupportedFormat`；
- 非重复扫描按 `frame_duration_ms` 时间切帧，IMU 加速度由 g 换算为 m/s²；
- `time_type` → `TimestampSync` 映射，NoSync/PPS 不伪造绝对时间；
- 默认单播，组播作为可选自定义 JSON；
- 编译期 `DIESEL_BUILD_DRIVER_LIVOX=ON/OFF`；OFF 时 `open()` 返回 `kSdkUnavailable`；
- `DIESEL_LIVOX_BUILD_TOOLS=ON` 提供 `diesel_livox_dump`
  （PCD + 俯视 PPM；`--stream` 逐点流式 stdout，统计走 stderr）与
  `diesel_livox_config`（读回 → 下发雷达 IP/姿态/主机端口 → 再读回校验）。

Hikvision 驱动特性：

- `detail::MvsApi` 抽象掉全部 `MV_CC_*` 调用，单测用 mock、编译期 OFF 时退化到
  stub（所有操作 `kSdkUnavailable`），上层加载路径不变；
- 设备选择按 `serial` → `user_defined_name` → `model`+`index` → `ip` 依次收窄，
  条件不足一律报错，**不猜**；枚举结果按 serial 去重（主机双 IP 会让同一相机出现两次）；
- 只映射 8 位 Mono/Bayer 五种格式，其它格式的帧被拒绝并计 `sdk_errors`；
- 时间戳三条路径：PTP 从设备 tick 换算、标定偏移校正主机时钟、无同步时按
  接收时刻减去曝光延迟，都不成立则零 stamp + `kNoSync`；
- 运行期调参走 `Camera::apply()`，节点写入失败保留 MVS 原始码供现场对照；
- `DIESEL_HIKVISION_BUILD_TOOLS=ON` 提供 `diesel_hikvision_dump`
  （配置 + 取 N 帧 + 帧率/丢帧统计，`--trigger-software` 走软触发）；
  构建期找到 SDL2 时还支持 `--view` 开窗口实时预览画面（可选依赖，
  找不到也不影响工具其余功能）；
- USB3 不再依赖 MVS：`DIESEL_HIKVISION_NATIVE_USB3` 默认 `AUTO`（找到 libusb-1.0
  即开），原生后端覆盖枚举/open/ABRM/GenCP 1.1/manifest/GenICam 节点读写；
  `diesel_hikvision_up --transport usb3 --probe` 打印 model/serial/transport 并验证
  `start()` 的 S4 边界（返回 `kNotSupported`，不进入取流）；
  `DIESEL_HIKVISION_USB3_BACKEND=mvs` 可把 USB3 临时切回 MVS 后端（默认不设置
  = 原生接管，值大小写不敏感）；
- 单次读按 12 B 帧头声明的 payload 长度收满：2048/2060 B 真机通过，≥4096 B 设备
  不回应但链路自行恢复；1500 B 分片是时延策略，不是设备硬上限。

**设备自举**：作为硬件抽象层的一部分，本仓必须能一键把雷达 / GigE 相机
所在的物理网口挂进对应网桥、配置主机地址与巨帧 MTU，也要让 USB3 相机在
没有 MVS 安装包的机器上以普通用户身份直接可用，而不要求操作手现场
`sudo ip link` 或手工排查 udev：

- 只读探测拓扑（`diesel/platform/net/net_types.hpp`，含 sysfs MTU）→ 幂等规划
  （`plan_link`）→ 授权执行（`ensure_link`，失败自动回滚）；
- 编排层 `diesel/platform/net/bootstrap.hpp` 由雷达与相机工具共用：非 root 自动
  `pkexec` 调 `diesel-net-helper`，链路已就绪则跳过；
- NetworkManager 优先（创建 `diesel-<iface>-slave` profile，重启不丢），
  没有 NM 时回退 rtnetlink；两条路径都实现 `set_mtu`；
- 物理口已属于另一个网桥时默认拒绝，避免把雷达口从 `br-lidar` 静默抢走；
  确需迁移时显式传 `--allow-reassign-master`；
- MTU 设置失败只 warning 不阻断：GigE 720×540@125 Hz 在 1500 下实测可跑，
  9014 是推荐值而非硬前提；
- 特权只来自 polkit：`diesel-net-helper` 装到 libexec，动作
  `org.diesel.netconfig.bootstrap` 只放行该程序；
- 雷达参数下发走 `diesel_livox_config`，默认只读回校验，`--set-lidar-ip`
  等显式开关才改写，写后必读回；
- USB3 权限自举：本仓带 `99-diesel-usb3vision.rules`（`idVendor=2bdf`、
  `0660`/`plugdev`，只放宽权限、不夺走 MVS 规则已匹配设备的归属），
  `cmake --install` 后位于 `share/diesel/udev/`，离线两步装进
  `/etc/udev/rules.d/` 再 `udevadm control --reload-rules && udevadm trigger`；
  权限不足时 `usb3_permissions` 给出含规则名与两条命令的修复提示；
- USB3 协议级自举（USB3 Vision 控制通道）由 PR #33 实现并合入 `dev`，覆盖
  枚举、GenCP 1.1、manifest/GenICam 节点读写与权限诊断；GVSP 取流不在本轮范围
  （S4 单开 PR）；运行时可用 `DIESEL_HIKVISION_USB3_BACKEND=mvs` 把 USB3 交回
  MVS 后端。

**急停硬路径**：最终安全降级（`cmd_vel` 超时归零、发射机构断电）**不依赖中间件**，
位于最靠近执行器的执行器抽象内部，使用独立实时线程 + 超时定时器，
时间源固定为 `SteadyClock`（见 [时间与时钟](docs/time_and_clock.md)）。

## 纪律



- **零业务语义**——不知道该车是哨兵还是步兵

- **不直接到处使用 ROS 2**——否则无法单测、无法去 ROS 化、无法换中间件

- 依赖方向恒为「**实现依赖抽象**」：抽象接口在本仓，具体驱动在本仓之下的插件目录

- 接口稳定；生产构建可关闭可观测实现，但**接口不变**

## 上下游

| 方向 | 对象 |
|---|---|
| **上游**（本仓依赖谁） | `diesel_interfaces` |
| **下游**（谁依赖本仓） | `diesel_localization` · `diesel_vision` · `diesel_auto_aim` · `diesel_navigation` · `diesel_decision` · `diesel_robots` · `diesel_ws` |

## 设计文档

- [时间与时钟](docs/time_and_clock.md)——时钟域、`use_sim_time` 语义、急停时间源
- [参数系统](docs/parameter_system.md)——schema、校验、YAML、热加载与线程模型
- [统一配置解析栈](docs/config_stack.md)——分层、include、环境变量、来源追踪与导出
- [三层架构契约](docs/architecture_layers.md)——Exchange / Hardware Adapted / Lower Driver 的分层、命名冻结与验收
- [Hardware Adapted 架构](docs/hal_architecture.md)——生命周期、线程模型、帧池与零拷贝边界、厂商码归属
- [传感器驱动封装调研](docs/hal_sensor_driver_research.md)——海康 MVS 与 Livox SDK2 的 Adapted 封装方案
- [Livox 驱动](docs/driver_livox.md)——运行时、包解析、组帧、时间同步与多雷达
- [Hikvision 驱动方案](docs/driver_hikvision.md)——MVS 接入序列、`MvsApi` 隔离、取流线程、配置映射与时间戳
- [相机配置](docs/camera_config.md)——`camera.*` 键空间、静态/动态分级与运行时调参契约
- [驱动部署](docs/driver_deployment.md)——SDK2 构建、网络、PPS/PTP 与运行环境
- [厂商 SDK 打包调研](docs/sdk_packaging_survey.md)——RM 战队如何打包与调用 MVS 等闭源相机 SDK（横评）
- [雷达网络自举](docs/net_bootstrap.md)——拓扑探测、NM/netlink 双后端、polkit 与回滚
- [RoboLink 协议对账](docs/robolink_protocol_review.md)——候选线协议逐字段核对，待电控确认

## 参考

- [算法结构](https://github.com/ZQU-Foray/foray_docs/blob/main/algorithm_structure.md)
- [仓库结构](https://github.com/ZQU-Foray/foray_docs/blob/main/repository_structure.md)
- [组织贡献指南](https://github.com/ZQU-Foray/.github/blob/main/CONTRIBUTING.md)

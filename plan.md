# 开发计划

## 任务列表

- [x] 2026-11-14：将PR #6频率查询修复移植到最新Diesel命名基线，增加异常诊断及边界mock测试
- [x] 2026-12-09：三层重构（Issue #17）契约冻结 → Exchange 包落地 → hal→adapted 改名与厂商码上移 →
      Lower Driver 侧复用 → 文档 / CI 收尾 → §五 验收逐条状态见文末「三层重构验收」表（四条已勾、
      #5/#6 仍未勾）；实机 HIL 与真实 SDK 构建仍为现场欠账
- [x] 2026-12-10：按 PR #18 review 6274056446 的 14 条意见修复——RosSource 解绑守卫与异常安全
      （P0-1 / P2-1 / P2-2）、绑定表与析构语义注释（P2-3 / P2-4）、驱动侧重复常量与包头长度
      （P2-5 / P2-6）、文档改名残留与通道现状（P1-1 / P1-2 / P2-11）
- [x] 2026-12-12：USB3 Vision 控制通道脱离 MVS SDK（Issue #22 / #19）——S0 udev 规则与权限
      修复提示、S1 U3V 控制核心、S2 manifest/GenICam 节点、S3 `NativeMvsApi` + 按 transport
      分派 + `camera_up --transport usb3` 全部落地；真机 MV-CS016-10UC HIL 47/47 + 15/15，
      `--probe` 退出 0；S4（GVSP 取流）/ S5（韧性运维）当时显式挂起
- [x] 2026-12-13：USB3 原生通道 S4 GVSP 取流落地——SIRM 协商 + UVSP 帧组装 +
      `NativeMvsApi` 实装 + `camera_up --transport usb3 --frames N`；真机 30 帧
      1440x1080 BayerRG8、约 49.5 Hz、丢弃/超时均 0，`--probe` 真实取帧 EXIT=0；
      `build-s4` 274/274、native OFF 198/198
- [ ] USB3 原生通道的 S5 韧性（拔插恢复/事件通道/多相机/长跑），单开 PR
- [ ] 换一台主机复跑 USB3 HIL（权限路径与 libusb/MVS 共存尚未在他机验证）
- [ ] 将本地修订提交并更新PR #6，重新触发远端CI（由用户操作）
- [ ] 现场补两驱动的真实 SDK 构建与 HIL 复跑（改名后必须重验，见 decision.md 欠账第 1 条）

- [x] 定义时间与时钟抽象（含 `use_sim_time` 语义）
- [x] 搭参数系统骨架（schema + 校验 + 热加载）
- [x] 定义 Hardware Adapted 抽象接口（传感器 / 执行器 / 设备生命周期；`link` 物理链路归 Lower Driver）
- [x] 建立 USB CDC 设备打开/关闭的最小构建与无硬件测试骨架
- [x] 验证 USB CDC 二进制字节收发与 CRC-32/ISO-HDLC 的离线测试向量
- [x] 候选 RoboLink 零槽保活帧离线组帧与独立黄金字节测试（不代表电控端已支持）
- [x] 候选 RoboLink 字节流解析器：半帧、连帧、垃圾前缀、坏头及 CRC 失败恢复的离线测试
- [x] 候选 RoboLink 零槽/单槽/多槽帧与八类消息载荷的编解码/校验，完成 USB 字节通道离线串接
- [x] 按已合入 `diesel_interfaces` 的 RoboLink v0.2 候选稿更新云台角 rad 与姿态反馈的离线测试向量
- [x] 离线实现主机握手、心跳、状态回读、500 ms 超时及设备重开状态机
- [ ] 验证发送调度的频率/延迟，并与 MCU 固件进行只读/禁能联调
- [ ] 完成 v0.2 与电控固件逐字节对账及失联动作验收；在此之前不发送控制指令到硬件
- [ ] 与自瞄组补齐云台系目标到世界系目标角的转换和图像—IMU 时间对齐，再开放真实云台控制
- [ ] USB CDC 设备参数配置与错误恢复策略细化（波特率/超时/重试）
- [ ] 接一个真实驱动跑通「一个传感器 → 一个话题」
  - Livox 驱动代码与 mock 测试已完成；真实 SDK 构建 + HIL 已通过
  - Hikvision 相机驱动代码、81 个 mock 单测与 MV-CS004-10GC 实机取流已通过
- [ ] 实现急停硬路径（独立实时线程 + 超时定时器）

### 任务 1 交付物

- `src/diesel_platform_core/include/diesel/platform/time/`
  - `Duration` / `Timestamp` 强类型；
  - `Clock` 接口 + `SystemClock` / `SteadyClock` / `ManualClock`；
  - 三个时钟域与 `use_sim_time` 就绪/跳变语义；
- 设计说明：[docs/time_and_clock.md](docs/time_and_clock.md)；
- 单测：`src/diesel_platform_core/test/time/clock_test.cpp`。

### 任务 2 交付物

- `src/diesel_platform_core/include/diesel/platform/param/`
  - 类型化 schema、声明校验、范围/枚举校验；
  - 不可变快照 + 原子替换的存储；
  - 多来源分层（对应 `shared.yaml` + `<robot>.yaml`）；
  - YAML 文件来源（严格未知键、按 schema 解析类型）；
  - 初始加载 / 热加载门面，整批原子生效；
- 设计说明：[docs/parameter_system.md](docs/parameter_system.md)；
- 单测：`src/diesel_platform_core/test/param/`。

### M1 交付物（HAL 前置）

- 包合并：`diesel_platform_core/` → `diesel_platform/`；
  `diesel_platform_core` 与后续 `diesel_platform_hal` 为同包两个 target；
- `src/diesel_platform_core/include/diesel/platform/result/`
  - `ErrorCode` / `Error` / `Result<T>` / `Result<void>`；
  - 驱动原始错误码保留在 `Error::vendor_code`；
- 单测：`src/diesel_platform_core/test/result/result_test.cpp`；
- 决策记录：`decision.md` 的包合并、配置栈归属、通用错误类型条目。

### M2 交付物

- `src/diesel_platform_core/include/diesel/platform/container/spsc_queue.hpp`
  - 有界、无锁、单生产者/单消费者；
  - 容量向上取 2 的幂；满时 `try_push` 返回 false 并累计 `dropped()`；
  - `T` 要求可默认构造、移动构造/赋值不抛异常；
- 单测：`src/diesel_platform_core/test/container/spsc_queue_test.cpp`；
- TSan 并发用例通过。

### M3 交付物

- `src/diesel_platform_core/include/diesel/platform/config/`
  - `ConfigDocument` / `ConfigLayer`：分层与可选层；
  - `ConfigResolver`：YAML 加载、顶层 `include`、`${ENV}` 替换、
    `DIESEL_<PARAM>` 覆盖、来源追踪；
  - `ConfigSnapshot`：已校验值 + provenance；
  - `ConfigExporter`：dump / Markdown schema / JSON Schema；
  - `ConfigTool`：validate/dump/schema 门面（可执行文件待 HAL schema 落地）；
- 复用 `param` 的 `ParamSchema` / `ParamValue` / `ParamStore` 做校验与宽化；
- 设计说明：[docs/config_stack.md](docs/config_stack.md)；
- 单测：`src/diesel_platform_core/test/config/`；ASan/UBSan 通过。

### M4/M5 交付物

- `src/diesel_platform_core/include/diesel/platform/hal/`
  - `Device` / `Camera` / `Lidar` 生命周期与读取接口；
  - `ImageFrame` / `PointCloudFrame` / `ImuSample` / `TimestampSync`；
  - `CameraConfig` / `LidarConfig` / `DeviceSelector` / `TriggerConfig`；
  - `FrameLease`（move-only）+ `FramePool`（最新帧邮箱、固定槽位、无锁读写）；
- 同包新增 `diesel_platform_hal` interface target，导出 `diesel_platform::hal`；
- 单测：类型/默认值、发布/获取、替换丢帧、槽位耗尽、租约晚于池销毁、
  单写单读并发；ASan/UBSan/TSan 通过；
- 设计说明：[docs/hal_architecture.md](docs/hal_architecture.md)。

### M6 交付物

- `src/diesel_platform_core/include/diesel/platform/hal/config_binder.hpp`
  - `make_camera_param_schema()` / `make_lidar_param_schema()`；
  - `bind_camera_config()` / `bind_lidar_config()`；
  - 跨字段约束：transport 与 serial/ip、trigger 与 frame_rate、像素格式支持；
- `diesel_platform_hal` 从 interface 转为普通库；
- `test/hal/fake_sensor.hpp`：FakeCamera/FakeLidar，覆盖生命周期、超时、恢复；
- 单测：ConfigBinder + Fake 传感器；ASan/UBSan 通过。

### M6+ 相机配置扩展（2026-10-24，已完成）

> 本节数字是 2026-10-24 的历史快照，当前计数见「测试计数口径」。

- 目标：上游 robots 仓只写 conf，就能覆盖相机的设备选择、几何、采集、触发、传输、
  缓冲与时间语义；设计见 [docs/camera_config.md](docs/camera_config.md)；
- `hal/types.hpp` 新增 `AutoMode` / `TimestampSource`；`CameraConfig` 扩到 42 个键，
  新增 binning/decimation、自动曝光/增益及其上下限、包长/包间隔/心跳、
  帧池内存上限、`timestamp_source`；`TriggerConfig` 增加显式 `source`；
- `ParamManager` 增加变更监听：`add_change_listener` / `remove_change_listener`、
  `ParamChange`、`diff_snapshots` 增量比对、锁外派发、回调异常隔离；
- `Camera` 新增非纯虚 `apply(CameraTuning)` / `trigger()` / `supported_keys()`，
  子类不实现也能编译（默认 `kNotSupported`）；
- 单测：`config_binder_test` +5、`manager_test` +5，全套 163 个用例通过；
- 驱动侧 `supported_keys()` 已在 B4 补齐（42 键，与 schema 逐项相等）；
  未做：`SensorInfo` 补同步可观测字段。
- B4 相机契约统一（2026-12-05）：像素格式以 `types.hpp` 为唯一事实来源、自动曝光
  不下发 `ExposureTime`、帧率与触发互斥改文档为配置期错误、驱动的
  `kUnsupportedFormat` 分支改为可达、`camera.net_export` 补实现（`open()` 去重前
  按 `nNetExport` 过滤）；口径见 [decision.md](decision.md)。

### M7/M8 交付物（Hikvision）（2026-10-24，已完成）

设计与取舍见 [docs/driver_hikvision.md](docs/driver_hikvision.md)。
- 隔离方式沿用 Livox：`detail::MvsApi` 虚接口，`src/hikvision/mvs_api_real.cpp`
  是唯一 include `MvCameraControl.h` 的翻译单元；公共头只有 HAL 类型；
  `DIESEL_BUILD_DRIVER_HIKVISION=ON/OFF` + `DIESEL_MVS_ROOT`（须同时给出
  `-DDIESEL_MVS_PROVIDER=PREBUILT`，否则 CMake 会以「未使用变量」告警并落回 stub），ON 找不到 SDK 直接
  `FATAL_ERROR`；core/backend 两个 OBJECT 目标，mock 测试不链 MVS。
- 取流模型不同于 Livox：`MV_CC_GetImageBuffer` 是阻塞调用，取流线程即生产者，
  链路为 `GetImageBuffer → memcpy 到 FramePool → FreeImageBuffer`（同线程），
  不需要原始包环与解析线程；超时 100 ms 走正常控制流，不 `sleep` 轮询。
- 设备选择严格按 HAL 约定（serial > user_defined_name > model+index > ip）：
  空 selector 返回 `kInvalidArgument`，多候选返回 `kDeviceAmbiguous`，不默认取第 0 个；
  枚举结果按 serial 去重（主机双 IP 会让同一相机出现两次）。
- 时间戳：只用 `nDevTimeStampHigh/Low` + 标定偏移和/或主机接收时刻；
  `nHostTimeStamp` 单位未定义，不使用。
- 已完成：
  - HAL 参数缺口 1/2/3 已补齐（`device_to_host_offset_ns` /
    `exposure_to_host_latency_ns`、`trigger.debounce_us` 进 schema 与 binder）；
  - `src/diesel_platform_driver_hikvision/`：公共工厂、生命周期与取流、节点映射、
    时间换算、错误映射、stub 与真实后端（`mvs_api_real.cpp`）；
  - 81 个单测（生命周期 / 配置映射顺序 / 时间三路径 / 超时与掉线 / 帧池计数 /
    后端能力），`DIESEL_BUILD_DRIVER_HIKVISION=OFF` 与 `=ON` 两种配置全绿；
  - `diesel_hikvision_dump`：配置 + 取 N 帧 + 帧率/丢帧统计 + 软触发循环；
  - `diesel_hikvision_dump --view`（2026-10-25）：构建期找到 SDL2 时开窗口
    实时预览，保持原始宽高比、首帧到达后才建窗，ESC/q/关窗即停流；
    合成棋盘帧截屏采样验证无偏色且 4:3 不拉伸；
  - 实机 HIL（MV-CS004-10GC）：720×540 @ 118–127 Hz，200 帧 0 丢包，
    ROI 640×480、曝光/增益下发、软触发均验证通过。
- 仍未做：拔插恢复的实机验证（`recover()` 退避逻辑有单测覆盖）、30 分钟长跑；
  部署步骤补进 `docs/driver_deployment.md` §4 也待办。

### M9/M10 交付物（Livox）

- `src/diesel_platform_driver_livox/`（纯 CMake，不依赖 ROS）
  - 公共工厂 `driver::livox::make_lidar(const adapted::LidarConfig&)`，公共头无 SDK 类型；
  - `livox_api.hpp` 函数表抽象 + stub/真实实现，`DIESEL_BUILD_DRIVER_LIVOX` 开关；
  - `LivoxRuntime`：进程级 SDK 引用计数、handle 路由、sink 墓地；
  - 原始包环（`SpscQueue<PacketSlot>`）+ 解析线程 + `FramePool` 组帧；
  - 包解析：0x01 高精度 / 0x02 低精度 / 0x03 球坐标 / 0x00 IMU；
  - 时间映射：`time_type` 0/1/2/3/4/未知 → `TimestampSync`；
  - Mid-360s（dev_type 35）：JSON 同时生成 `MID360` + `Mid360s`；
    SDK handle（`s_addr`）与按 IP 预绑定不一致时按 serial/IP 回退；
  - 非重复扫描时间切帧：`frame_duration_ms`（默认 100 ms）；
  - IMU 加速度 g → m/s²（`9.80665`）；
  - JSON 生成（0600）、本机 IP 校验、默认单播、多雷达、退避恢复；
  - SDK 依赖：`FindLivoxSDK2.cmake` + `LivoxSDK2::shared`；
    `DIESEL_LIVOX_SDK_PROVIDER=SYSTEM|PREBUILT`；
  - core/backend 目标拆分：mock 测试只链 core，任何开关下不依赖 SDK；
  - `DIESEL_DRIVER_LIVOX_HAS_SDK=0/1` 作为已安装产物能力导出；
  - `diesel_livox_dump`：PCD + 俯视 PPM 导出、`--self-test` 自检；
    `--stream` 逐点流式写 stdout（每帧 flush、统计走 stderr、
    `--frames 0` 持续输出、EPIPE 视为正常结束）；
- 文档：[docs/driver_livox.md](docs/driver_livox.md)、
  [docs/driver_deployment.md](docs/driver_deployment.md)；
- 单测：30 个用例（29 core + 1 backend），mock 覆盖生命周期、路由、恢复、解析、组帧；
  常规 / ASan+UBSan / TSan 全绿；安装后下游 `find_package` 通过；
- 跨仓：`diesel_ws/.repos` pin Livox-SDK2 v1.3.1，新增依赖/构建/环境脚本；
- **已完成**：真实 SDK2 构建、ON 编译/链接、下游消费；实机 HIL：
  Mid-360s `192.168.1.195`，2–3 帧 × 20064 点、IMU、PCD/PPM；
- **未完成**：双回波 `0x11`。

### M11 交付物（雷达网络自举与参数注入）

- `src/diesel_platform_core/include/diesel/platform/net/`
  - `net_types.hpp`：`Ipv4` / `InterfaceInfo` / `Topology` / 只读 `probe_topology()`；
  - `process.hpp`：`ProcessRunner` 抽象（不经过 shell）；
  - `backend.hpp` + `nm_backend.hpp` + `netlink_backend.hpp`：NM 优先、netlink 回退；
  - `setup.hpp`：`plan_link()` 纯规划、`ensure_link()` 执行 + 逆序回滚、`select_backend()`；
- `src/diesel_platform_core/apps/diesel_net_helper.cpp`：libexec helper，参数白名单，
  polkit 动作 `org.diesel.netconfig.bootstrap` 只放行该程序；
- 驱动控制面：`LivoxApi` 增 set_lidar_ip / set_install_attitude / set_pps_sync_mode /
  set_host_port_cfg / set_rmc_sync_time / query_internal_info；`LivoxControl`
  统一重试与写后读回；`diesel_livox_config` 工具；
- `diesel_lidar_up`：链路就绪检测 + pkexec 调 helper + 驱动启动 + 读帧健康确认
  （退出码 2/3/4/5/6 区分驱动、网络与无帧）；
- 文档：[docs/net_bootstrap.md](docs/net_bootstrap.md)，
  `docs/driver_deployment.md` §2.2 改为 helper 自举；
- 单测（M12 快照）：平台 150 个用例（net 新增 32 个）、驱动 36 个（控制面 6 个）全绿；
- **待 HIL**：实机雷达当前断线（`enp0s31f6` 无载波），helper 已能经 NM
  创建 `diesel-enp0s31f6-slave` 并给出"没有载波"警告。

### M12 交付物（USB CDC 与候选 RoboLink）

> 本节数字是 M12 当时的历史快照，当前计数见「测试计数口径」。

- `diesel_platform/include/diesel/platform/link/`（命名空间 `diesel::platform::link`）
  - `usb_cdc_port.hpp`：设备路径与 fd 生命周期、原始字节读写；
  - `robolink_crc.hpp`：CRC-32/ISO-HDLC；
  - `robolink_frame.hpp`：零槽保活组帧；`robolink_frame_parser.hpp`：字节流切帧与重同步；
  - `robolink_codec.hpp`：零槽/单槽/多槽帧 + 八类载荷的显式小端编解码；
  - `robolink_byte_channel.hpp`：设备↔帧层桥接（单帧待发、部分写入）；
  - `robolink_host_link.hpp`：主机握手/心跳/回读/超时/重开状态机；
- 同包新增 `diesel_platform_link` 库目标（EXPORT_NAME `link`），并入
  `diesel_platform_tests`；
- 单测：`diesel_platform/test/link/` 56 个用例（设备生命周期、CRC 向量、组帧黄金字节、
  半帧/连帧/坏头恢复、载荷往返、字节通道、主机链路）；
- **本地无硬件验证**：`cmake -S diesel_platform -B build/platform -DCMAKE_BUILD_TYPE=Debug`
  + `cmake --build` + `ctest` → 192/192 通过（含 link 21 个）；
- 文档：[docs/robolink_protocol_review.md](docs/robolink_protocol_review.md)；
- **未完成**：与 MCU 固件逐字节对账、发送频率/延迟验收、实机联调、失联动作验收。

### M13 交付物（设备网络自举：Hikvision GigE + MTU + 跨桥保护）

> 本节数字是 M13 当时的历史快照，当前计数见「测试计数口径」。

- `net` 层：`InterfaceInfo::mtu`（sysfs 读，0=未知）、`NetBackend::set_mtu`
  （NM 走 `802-3-ethernet.mtu`，netlink 走 `IFLA_MTU`）；
- `plan_link`：动作序加 `set_mtu(物理口) → set_mtu(网桥)`，MTU 失败只 warning；
  物理口已属另一桥时默认 `kInvalidArgument`，`allow_reassign_master` 显式放行；
- `link_ready`：`(topology, iface, bridge, host_ip=nullopt, min_prefix=16,
  min_mtu=nullopt)`，空地址只校验挂桥/载波，MTU 0 视为未知；
- `net/bootstrap.hpp`：`bootstrap_link()` 编排（探拓扑 → 判就绪 → pkexec →
  helper），雷达与相机共用；`diesel_lidar_up` 删除本地拼装，改为调用它；
- `diesel-net-helper`：新增 `--mtu 576-65535` 与 `--allow-reassign-master`；
- Hikvision：`camera_bootstrap`（LLA/同网段地址规划）、
  `diesel_hikvision_up`（挂 `br-camera` → 地址 → MTU → 枚举 → 取 3 帧），
  USB3 只做可见性检测 + TODO（2026-12-12 已由 M16 原生控制通道取代，见「M16 交付物」）；
- 文档：[docs/net_bootstrap.md](docs/net_bootstrap.md) 去雷达限定，
  `docs/driver_deployment.md` §2 加桥隔离/MTU、§4 加一键自举与 USB3 TODO；
- 单测（M13 快照）：平台 178 个用例（net MTU / 跨桥 / bootstrap），Hikvision 88 个
  （新增地址规划 5 个），Livox 36 个回归全绿；
- **待 HIL**：相机口 `enp0s13f0u1` 的实机自举与取帧（需现场授权改网络）。

### M14 交付物（目录布局与包命名规范化）

- 仓根 = colcon 空间根：三个包迁入 `src/`，仓根只保留文档五件套、`docs/`、`.github/`
  与构建产物目录（`build/`、`install/`、`log/`，不入库）；
- 核心包更名 `diesel_platform_core`（`package.xml` 名 / CMake `project()` / 包配置导出
  文件名），`find_package(diesel_platform_core)` 供两个驱动与后续 ROS 适配层消费；
  **导出命名空间仍为 `diesel_platform::core|hal|net`**，下游链接不变；
- 包内骨架固化：C++ 可执行小工具进 `apps/`（core `diesel_net_helper`；hikvision
  `camera_dump`/`camera_up`/`viewer`；livox `livox_dump`/`livox_config`/`lidar_up`），
  polkit 动作与免密规则进 `data/polkit/`，包内不再有 `tools/`；
- `README.md`、`tree.md`、`docs/**` 的路径与包名同步；
- CI 新增 `dir-layout`：包不得平铺仓根、`src/` 下包名须与目录一致、工程包须有
  `include/` + `test/`、包内禁用 `tools/`（脚本类包豁免）；
- 决策留痕：[decision.md](decision.md)「2026-10-25 目录布局与包命名规范化」。

- [x] 2026-12-05：配置栈与容器批次（B3）：include 深度/文件数上限（32/1000，超限
      `kSourceFailure`，ASan 复跑不再栈溢出）、多余 `DIESEL_*` 与跨 include 重复键报错或
      留痕（`superseded` + `ConflictPolicy`）、环境变量归一化冲突报错、`schema_json` 改嵌套、
      `hot_reloadable` 默认改 `false` 并新增 `bind_camera_tuning`、SPSC 队列改为每槽原子
      序号配对、`FramePool::dropped()` 修正读者持有期漏计
- [ ] 配置栈后续：参数序列/数组类型、`supported_keys()` 配置期比对（`camera-config --check`，
      当前只提供 `bind_camera_tuning`，比对工具另立条目）
- [x] 2026-12-12：CI 门禁回收到仓内（Issue #29）。组织仓 #26 删除了 `ci-cxx-cmake` /
      `ci-cxx-sdk` / `ci-check-dir-layout` / `ci-check-layer-gate` 四个 reusable workflow，
      `dev` 的 `ci.yml` 因残留 4 处 `uses` 会整体 `startup_failure`；本 PR 去掉这 4 处引用，
      改为仓内作业 `cxx-cmake` / `cxx-sdk-hikvision` / `cxx-sdk-livox` / `check-dir-layout` /
      `check-layer-gate`。目录规范与依赖方向的判定逻辑落到 `scripts/ci/check-dir-layout.sh`、
      `scripts/ci/check-layer-gate.sh`，两者带 `--self-test` 负例自检，CI 作业先自检再校验，
      把「故意违规必须红」固化成长期门禁。同时用 clang-format 23.1.5 收敛 25 个文件的存量
      格式（`lint-c` 恢复绿）。决策留痕：decision.md「2026-12-12 门禁回收到仓内」。

- [x] 2026-12-12：`dev` 合入三层分支（给 PR #18 解冲突）。`ci.yml` 以 `dev`（#32）为基线，
      保留门禁的脚本化实现与负例自检，再把三层布局适配重新落上去：`ros2` 保持
      `-DDIESEL_PLATFORM_WITH_ROS=ON`；`cxx-cmake` 恢复 `diesel_platform_exchange` 的探测
      与构建，并以 `WITH_ROS=OFF` 跑 ipc 单测（`739c9a1` 内联实现时漏掉，`3e2e399` 曾加过）。
      决策留痕：decision.md「2026-12-12 合并 dev 到三层分支」。

### M15 交付物（三层重构：Exchange / Hardware Adapted / Lower Driver，Issue #17）

> 契约：[docs/architecture_layers.md](docs/architecture_layers.md)；裁决：[decision.md](decision.md)
> 「2026-12-09 三层重构」条。本节只登记 `git log` 可见的提交，不写未提交的工作区改动。

提交链 `refactor/three-layer-architecture`（自 `8e0915b` 起，逐条可 `git show`）：

| 逻辑单元 | 提交 | 内容 |
|---|---|---|
| 契约冻结 | `8e0915b` | 新增 `docs/architecture_layers.md`，重画 `docs/hal_architecture.md`，decision.md 增 2026-12-09 条 |
| hal 包改名 adapted | `568be7f` | 目录 `include/diesel/platform/hal/` → `adapted/`、命名空间 `hal` → `adapted`、target `diesel_platform_adapted` / `EXPORT_NAME adapted`；不提供 `hal` 别名 |
| link 注释口径 | `03c7394` | 修正 core 注释里残留的 HAL 措辞（`link` 归 Lower Driver，target / 命名空间不动） |
| Exchange 骨架 + ipc | `5f0862d` | 新包 `src/diesel_platform_exchange`；`Source<FrameT>` 抽象、`make_source(Camera/Lidar)`、`exchange_ipc` 零拷贝直通 |
| Exchange ipc 测试 | `eba18ef` | 出口等价性（逐字段 / 载荷字节）、单消费者绑定、错误与 `vendor_code` 透传 |
| 绑定表拆源 | `4e60c27` | 设备绑定表移入 `src/binding.cpp`，ipc 与 ros 共用而不让 ros 依赖 ipc |
| 厂商码上移（Adapted） | `69cf39e` | `MV_E_*` → `ErrorCode`（`adapted/mvs_error.*`）、Livox 包解析错误（`adapted/livox_packet_error.*`）进 Adapted |
| 厂商码上移（续） | `9f63b38` | 驱动侧改调 Adapted 翻译入口；聚合头收录翻译入口 |
| 厂商码对账 | `5e612a3` | 跨驱动对账断言：错误码与 `vendor_code` 逐位相等，不断言整串文案 |
| Livox 驱动复用 | `49f0e82` | 删除 Livox 驱动内的本地映射，厂商码复用 `adapted` |
| exchange_ros | `4d85c66` | `exchange_ros` 发布通道（`DIESEL_PLATFORM_WITH_ROS=ON`）+ 时间对照测试（§8 逐纳秒对照、未同步零戳、非零原始戳不发布） |
| 格式收敛 | `bc0e1ca` | clang-format 收敛 ros 时间对照测试 |
| 契约补 §6.3 | `15503fe` | 补 `Source<FrameT>::time_info()` 冻结语义（Issue #17 验收 #3 的载体：`TimeInfo` 四字段 + `TimeDomain` 枚举）；§10 验收基线由种子值 308 更正为 324 |
| 契约更正 | `f106c52` | `kHostReceive` 的 `stamp_domain` 改为独立域（初版误归 `kDevice`）；补 `kPps` 仍归 `kDevice` 的理由 |
| 落地实录 | `a004953` | decision.md 增「落地实录」条：`568be7f` 属旧团队成果、并发提交打断、`ros_time_test.cpp` 覆盖找回、队长两次归因失误、`header.stamp` 实现语义 |
| tree / plan / README | `e8989b7` `dd00902` `ef2dc6e` | 词表删 `hal`、`link` 归 Lower Driver、`hal`→`adapted` 措辞全量替换 |
| CI 加入 exchange | `3e2e399` | `build-cmake` 探测与构建段加入 `diesel_platform_exchange`（显式 `WITH_ROS=OFF`），位于 core install 之后、驱动循环之前 |

- `exchange_ipc` 恒存在、纯 C++；`exchange_ros` 仅 `-DDIESEL_PLATFORM_WITH_ROS=ON`（默认 OFF），
  只有它能链接 `rclcpp` / `sensor_msgs`，且经 `ament_target_dependencies` 导出命名空间名（不写裸库名）；
- 改名后 `time/` 目录与 `diesel::platform::time` 命名空间、`link` 的 target / 命名空间**均未动**；
- **未完成**：hikvision 驱动的厂商码复用核验（本地映射是否仍有残留）、
  §6.3 `time_info()` 的实现落地（基底 `TimeDomain` / `TimeInfo` → `Source` 纯虚 → ipc/ros 各自实现）、
  两个驱动的实机复验（改名后原 HIL 结论不再自动成立）、
  Issue #17 §五 验收逐条核验（见「验收标准」）。

> 注：hikvision 驱动**已完成**改名跟进（`568be7f` 一次搬完，`9f63b38` 续做厂商码上移）。
> 上一版此处写的「hikvision 尚未跟进、该包构建失败」是 `t4` 期间的中途快照，
> 已由 `hikvision-dev` 实测推翻：该包在 `f106c52` 上构建并 `108/108` 全绿。

### M16 交付物（USB3 Vision 控制通道脱离 MVS：Issue #22 / #19）

> 分支 `pref/usb3-vision-native`，已 `git rebase dev`（基线 `f09c0ff`），记录时间
> 2026-12-12。本节记录到 `1bbaad4`（文档回写）为止；HEAD 以 `git log -1 --format=%h`
> 为准（plan/tree 回写提交紧随其后）。设计/验收全文见
> [docs/usb3_vision_native_plan.md](docs/usb3_vision_native_plan.md)。

提交链（`git log f09c0ff..HEAD`，13 个提交，50 文件 +13004/−57）：

| 逻辑单元 | 提交 | 内容 |
|---|---|---|
| 脚手架 | `704b3be` | `DIESEL_HIKVISION_NATIVE_USB3` 开关（`AUTO`/`ON`/`OFF`）、zlib/libusb 依赖、`src/hikvision/u3v/` 空骨架、`RegisterIo` 接缝 |
| S0（#19） | `41274f5` | `data/udev/99-diesel-usb3vision.rules`、`usb3_permissions` 纯函数提示、安装规则 |
| S1 | `876612b` | U3VCP 12 B 组帧/解帧、ABRM 字段表、libusb 传输层、`U3vControl` 门面 |
| S2 | `1d6a177` | manifest 表 → ZIP → GenICam XML → 节点树 → 类型感知读写 + Gain 换算 |
| S3 | `cf09db1` | `NativeMvsApi`、`DispatchMvsApi` 按 transport 分派、`camera_up --transport usb3`、`--probe` |
| 格式收敛 | `2df4edd` | clang-format 统一分支内新增文件 |
| 语义修正 | `1fa83ac` | 换算与枚举语义按 XML 事实修正（审计 P1-3/4/5） |
| 权限链 | `b9d2eaf` | USB3 权限诊断链 + claim 后端点状态修复 |
| udev 路径 | `c5ec09f` | 规则路径按配置期安装前缀解析（audit P2） |
| 文档落地 | `8b4abb2` | 首版 README / docs / tree / decision 记录 |
| 审计修复·收帧 | `019f2af` | 按帧头收满 U3V 接收帧、删「2048 必 wedge」误论、GenCP 版本改 1.1 |
| 审计修复·GenICam | `f076f1f` | 公式改两补码回绕、ZIP 聚合上限、MaskedIntReg 高位段、常量节点可读 |
| 审计修复·集成 | `36c3855` | 导出补 zlib/libusb、`DIESEL_HIKVISION_USB3_BACKEND=mvs` 回退、kAny 去重、CI 补 tools/consumer |
| 文档回写 | `1bbaad4` | README/docs/decision 按审计事实重写；`.dsh-tmp` 不再充当验收证据 |

- 新增源码：`src/hikvision/u3v/{register_io,protocol,abrm,transport,control,zip,xml,features,nodes,manifest}`、
  `src/hikvision/native_mvs_api.{hpp,cpp}`、`src/hikvision/usb3_permissions.{hpp,cpp}`、
  `data/udev/99-diesel-usb3vision.rules`；`camera_public_factory.cpp` / `mvs_api.hpp` /
  `camera_up.cpp` 接通分派、USB3 打开路径与运行期回退。
- 构建归属：`protocol`/`abrm`/`zip`/`xml`/`features`/`nodes`/`manifest`/`usb3_permissions` 进
  `diesel_hikvision_core_objects`（**不依赖 libusb**）；`transport`/`control`/`native_mvs_api` 只在
  `DIESEL_HIKVISION_NATIVE_USB3=ON` 时进 `diesel_hikvision_backend_objects`。依赖新增
  `ZLIB::ZLIB`（无条件）与 `pkg-config libusb-1.0`（native 时），导出包同步
  `find_dependency(ZLIB)` + 重建 `PkgConfig::LIBUSB`；理由与版本基线见 decision.md 同日条。

验收（2026-12-12，Ubuntu 22.04 / GCC 11.4 / CMake 3.22.1 / libusb 1.0.25）：

- 构建与单测：hikvision 包默认构建（`AUTO`→`ON`）`ctest` **239/239**；
  `DIESEL_HIKVISION_NATIVE_USB3=OFF` **198/198**；ASan+UBSan **239/239** 且 0 report；
  `DIESEL_HIKVISION_BUILD_TOOLS=ON` + SDK `OFF` 下两个工具编译通过；
  `clang-format --dry-run --Werror` 对全部改动文件 exit 0；四条目录/分层门禁 exit 0；
  core `ctest` 332/332（NDEBUG 下 2 条既存 skip）。
- 安装包：native ON / OFF 两个前缀各被一个独立 consumer 工程
  `find_package` + 链接 + 运行通过，native OFF 的 `ldd` 无 libusb/libz 传递。
- 真机 MV-CS016-10UC（`2bdf:0001`，S/N `DB2967158`，Bus 004 Device 007，固件
  `V4.5.3 251219 1723896`）：
  - 修复前 HIL 47/47 + 15/15（ABRM 17 成功/4 个 `0x8003`、manifest 100,375 B、GenICam
    XML 1,119,900 B、1685 节点、7 个目标节点 20 轮写后读回并恢复原值、Gain dB↔raw）；
  - 审计轮 HIL：`read_once(0x100000, 1500/2048/2060)` 全部成功、`read(100375)` 分片正常、
    大读后 `ModelName` 仍可读、**wedges=0**；
  - `diesel_hikvision_up --transport usb3 --serial DB2967158 --probe` 在本轮修复后
    **EXIT=0**（22:40 记录），打印 model/serial/transport 与「控制通道 OK，GVSP 取流留待
    S4」；`DIESEL_HIKVISION_USB3_BACKEND=mvs` 时按 MVS 语义失败且文案说明切回。
  - **设备侧观察（未销账）**：同一审计会话后段（22:41 起）设备 manifest 区
    （`0x60000`/`0x100000`）被固件重写成不可解析内容，此后 `--probe` 报 exit 5，直到
    **物理断电重连**为止。我方没有任何写该区域的代码路径（节点地址集合为
    `0x0`–`0xe1420`，manifest/数据区只读），旧 HEAD 二进制同样 exit 5，判为设备侧
    固件行为（此前已观察到该区域随相机状态重写、字节漂移）。
    **已闭环**：2026-12-13 10:09 断电重连（重新枚举为 Bus 004 Device 008）后
    `--probe` 再次 EXIT=0，manifest→ZIP→XML→节点链路完整；该现象记为 S5 韧性观察项。
- 独立验证与审计：四路只读审计（u3v/GenICam/集成/仓库）+ 独立验证复跑，结论与修复合入
  本节；审计明细（含未修项）在 decision.md「PR #33 审计修复」条。`.dsh-tmp/**` 不作为
  验收证据。
- S0–S3 完成状态：S0 ✅ / S1 ✅ / S2 ✅ / S3 ✅（控制通道；取流未做）。

**显式挂起**（S3 时点记录；S4 已于 2026-12-13 完成，见「M17 交付物」）：

- S4 GVSP 取流（iface2/`0x83`、streaming 命令、leader/payload 帧组装、丢包与时间戳）
  在 S3 时点**未开始**；**2026-12-13 已完成**，见「M17 交付物」。
- S5 韧性运维（拔插恢复、事件通道 `0x82`、心跳/会话、多相机、长跑）**未开始**。

**未验证项**（不得外推）：

- ACK id 错配、PENDING 应答、wedge 诊断只有伪端点单测与真机读路径，未在真机注入；
- 权限不足路径只在 root-only 节点与注入测试上验证，未在第二台主机复跑；
- `mvs` 回退端到端只在「无 SDK」形态下验证（本机无 MVS 真链接机）；
- 多相机、换主机、Windows 构建均未验证。

### M17 交付物（USB3 Vision GVSP 取流：S4）

> 分支 `feat/usb3-streaming`，记录时间 2026-12-13；HEAD 以
> `git log -1 --format=%h` 为准，下表为本逻辑单元的提交链。
> 设计/验收全文见
> [docs/usb3_vision_native_plan.md](docs/usb3_vision_native_plan.md) §8。

提交链（`git log --oneline`，7 个提交）：

| 逻辑单元 | 提交 | 内容 |
|---|---|---|
| 传输层 | `ee010f7` | U3V 传输层与门面支持取流数据通道（`ChannelMode`、`StreamEndpoint`、iface2 claim） |
| 协议层 | `70a922c` | SIRM 协商与 UVSP 帧组装（`compute_si_parameters` / `UvspFrameReader` / `UvspSession`） |
| 适配层 | `1a3328a` | `NativeMvsApi` 实装 GVSP 取流（`start_grabbing` / `stop_grabbing` / `get_frame`） |
| CLI | `46e5169` | `camera_up` 支持 USB3 按帧数取流（`--frames`、`--probe` 真实取帧） |
| 测试 | `12225b0` | 覆盖 SI 协商、UVSP 解析与取流适配（35 用例） |
| 文档 | `5abe366` | 回写 plan/decision/tree/docs §8 的 S4 落地状态与实测数据 |
| 格式 | `484c95d` | 对 S4 新增两文件补跑 clang-format 23.1.5（仅格式，无逻辑改动） |

- 新增源码：`src/hikvision/u3v/stream.{hpp,cpp}`（SI 协商、UVSP leader/trailer 解析、
  帧组装、取流会话，**不依赖 libusb**，进 `diesel_hikvision_core_objects`）；
  `test/hikvision/u3v_stream_test.cpp`（35 条离线用例，`FakeStreamEndpoint` 注入，无需相机）。
- `u3v/transport.*`：新增 `ChannelMode{kControlOnly,kStreaming}`、`StreamEndpoint`
  接口与 `BulkChannel::stream_endpoint()`；`open_libusb_channel(bus,address)` 原签名保留，
  新增带 mode 的重载。`kStreaming` claim 控制 iface0 与数据 iface2（事件 iface1
  尽力而为），打开时对全部 bulk 端点 `clear_halt` 一次；设备未声明数据接口返回 `kNotSupported`。
- `u3v/control.*`：`open*()` 增加 `ChannelMode`（默认 `kControlOnly`），新增
  `channel_mode()` / `stream_endpoint()` / `stream_capable()`，门面不再只是寄存器读写。
- `native_mvs_api.*`：`open_real()` 先按 `kStreaming` 打开，设备无数据接口时回退
  `kControlOnly`；`start_grabbing()` 建立 `UvspSession`，`stop_grabbing()` 幂等，
  `get_frame()` 原样交付 8 bit/pixel 的 Mono8 与 Bayer 四变体，10/12 bit 打包格式返回
  `kNotSupported` 并带像素格式原值。
- CLI：`camera_up --transport usb3 --frames N`（没有 `--grab`），与 GigE 共用取帧循环与
  统计输出；`--probe` 会真正 `start()` + 读一帧再判定，不再只验控制通道。
- 起流顺序（设备侧硬约束）：读 SBRM（ABRM+`0x1d8`）→ SIRM（SBRM+`0x20`）→
  `AcquisitionStop=1` → `AcquisitionStart=1` → 写 SIRM 六个 SI 字段
  （MaxLeader/PayloadSize/PayloadCount/Transfer1/Transfer2/MaxTrailer）→ `Control=1`。
  设备给出整帧载荷 `RequiredPayloadSize=1,555,200`、leader 52 B / trailer 32 B 与对齐
  要求，主机按单次 bulk IN 上限 16 KiB 切分后协商为 `payloadTransferSize=16384`、
  `payloadCount=94`、末块 `15104`（整帧 16,384 × 94 + 15,104 = 1,555,200 B），再把这组值
  写回 SIRM 六个字段；双方按同一组值收发包，主机不擅自合并成大包。对齐位取自 SIRM Info
  `0x00`（本机 1 B 对齐）。起流路径**禁止**再清数据端点 halt。
- 构建归属：`NATIVE_USB3=OFF` 时 `transport` / `control` / `native_mvs_api` 由 CMake 从
  目标源列表里裁掉（`stream.*` 仍编入 `diesel_hikvision_core_objects`），不是 `#if` 条件编译。
- 帧缓冲：`NativeMvsApi` 用内部 spare 帧池组装整帧，`camera.cpp` 再把结果拷进 `FramePool`
  槽位交付给上层；不是 `FramePool` 直接出帧。

验收（2026-12-13，Ubuntu 22.04 / GCC 11.4 / libusb 1.0.25）：

- 构建与单测：`build-s4`（`DIESEL_BUILD_DRIVER_HIKVISION=OFF`、
  `DIESEL_HIKVISION_NATIVE_USB3=ON`）**274/274**；
  `build-s4-native-off`（`NATIVE_USB3=OFF`）**198/198**；`build-s4-on`（真 MVS SDK）
  **271/273**，仅 `PlatformDispatch.HandlesStayOnCreatingBackend` 与
  `PlatformDispatch.RoutesUsb3AndGigEToDifferentBackends` 失败（`MV_CC_EnumDevicesEx2` 报
  `0x8000000C = MV_E_LOAD_LIBRARY`，本机无 MVS 运行库）；同基线 `73df980` 同样失败，
  判为环境限制非回归。dir-layout / layer-gate exit 0；格式门禁由 `484c95d` 补跑后 exit
  0——S4 新增的 `u3v/stream.cpp` 与 `test/hikvision/u3v_stream_test.cpp` 提交时尚未纳入整仓
  格式化，两个文件共 69 处违规由该提交纯格式化修复，补跑后 `build-s4` 仍 274/274。
- 真机 MV-CS016-10UC（`2bdf:0001`，S/N `DB2967158`，USB3 super speed，当次枚举
  Bus 004 Device 008）：
  - `--probe` **EXIT=0**，日志 `.dsh-tmp/hil-streaming/probe_run1.log`、
    `probe_run2.log`；连续 4 次会话（probe / grab30 / probe / grab30）全部 EXIT=0，
    无需重插，证明 `stop()` 后可再次 `start()`；团队复验另跑 8 次会话
    （`--probe`×2、`--frames 30`×2、`--frames 5`、同会话 `stop→start` 等，
    `.dsh-tmp/hil-streaming/*_s4_run*.log`）同样全部 EXIT=0。
  - 30 帧：`1440x1080 stride=1440`、BayerRG8、`seq=1..30`、`dev_no=0..29` 单调；
    平均帧率 **约 49.5 Hz**（两轮 49.54 / 49.55 Hz，29 帧 / 0.585 s）；
    统计 `收 31 帧 / 交付 30 / 丢弃 0 / 超时 0 / SDK 错误 3 / 字节 48211200 / 重连 0`，
    WALL 0.75 s（含 open+close）；日志
    `.dsh-tmp/hil-streaming/grab30_run1.log|grab30_run2.log`。
  - 上述 `SDK 错误 3` 不在取流路径：`camera.cpp` 的 `configure_locked()` 调
    `query_tick_frequency()`，依次尝试 `GevTimestampTickFrequency` /
    `TimestampTickFrequency` / `DeviceTicksFrequency` 三个节点；本机设备 XML 没有 tick
    频率节点，三次读取各记一条错误，故稳定为 3。`apply_config` 的 optional 节点实测为 0
    条错误；基线 `73df980` 同样稳定 3 条，属既有诊断口径，不是 S4 引入
    （`最后一次 SDK 错误码: 0x00000000`）。
  - 设备时间戳只取出未换算（已知缺口）：leader 的 `timestamp` 单调、相邻帧差
    ≈2,018,880–2,018,922 tick（换算约 100 MHz，属推断——设备未上报频率），已映射到 `Frame::device_ticks`；但设备 XML
    没有 tick 频率节点，`device_tick_frequency_hz=0`，`device_time_ns` 仍为 0、帧 `sync`
    恒为 `host_receive`。要拿到真实设备时间需补 tick 频率来源或从相邻帧差分估频，留 S5
    （`.dsh-tmp/hil-streaming/tscheck30_run1.log`）。
  - 重启会话的已知行为：`stop()` 不排空帧池，紧接着 `start()` 可能先交付 1 帧上一会话的
    帧（实测 `dev_no=10` 即此现象），随后设备帧号从 0 重新计数；影响低，是否在 `start()`
    清池需权衡 S0–S3 语义，留 S5。
  - 库层证据：`.dsh-tmp/hil-streaming/uvsp_session_30f.log`
    （`ok_frames=30 monotonic_timestamp=yes`）+ `.dsh-tmp/hil-streaming/uvsp_frame0.pgm`。
- 像素格式：设备实际上报 `0x01080009 = PFNC BayerRG8`（不是交接文档写的 Mono8
  `0x01080001`）；S4 支持 8 bit/pixel 的 Mono8 `0x01080001` 与 BayerGR8/RG8/GB8/BG8
  `0x01080008/09/0A/0B`，10/12 bit 打包格式返回 `kNotSupported` 并列出支持范围。

**遗留 S5**（本里程碑不做）：

- 事件通道 iface1 IN `0x82`（设备事件、流事件、时间戳同步）未接；
- 设备时基换算：补 tick 频率来源（设备节点/Wireshark 解码）或从相邻帧差分估频；
- 重启会话是否在 `start()` 清空上一会话残留帧（当前 `stop()` 不排空帧池）；
- 失步恢复路径里 mid-stream `clear_data_halt()` 的副作用未验证（`open` 时清已证安全，
  `AcquisitionStart` 后清已证会让相机停流）；若它停流，后续只会 `kTimeout`，S5 验证或
  改为不清 halt 重建会话；
- 拔插恢复与重枚举（当前重连计数恒 0，掉线只报错不自动恢复）；
- 错误码跨后端语义：原生运行期遇到不支持的 PFNC 返回 `kNotSupported`，MVS 配置期
  返回 `kUnsupportedFormat`，同一类失败在两后端错误码不同，S5 统一；
- 心跳/会话保活、多相机并发、长跑稳定性（本轮只跑 30 帧 ×4 会话）；
- GigE 真机回归、第二台主机权限路径、MVS 真链接机端到端；
- 设备 manifest 区被固件重写的观察项（2026-12-13 断电重连后 `--probe` 已复验 EXIT=0，
  仍留作 S5 韧性观察）。

## 构建选项速查

三包支持的 CMake 选项（未列出的可变项视为内部实现，不作为对外契约）：

| 选项 | 包 | 默认 | 说明 |
|---|---|---|---|
| `DIESEL_PLATFORM_BUILD_TESTS` | 三包 | `ON` | 关掉可省掉编译测试与 gtest 依赖 |
| `DIESEL_BUILD_DRIVER_HIKVISION` | hikvision | `OFF` | `OFF` 时驱动用 stub，`open()` 返回 `kSdkUnavailable` |
| `DIESEL_MVS_PROVIDER` / `DIESEL_MVS_ROOT` | hikvision | `SYSTEM` / 空 | `PREBUILT` 时必须给 `DIESEL_MVS_ROOT` |
| `DIESEL_HIKVISION_BUILD_TOOLS` | hikvision | `OFF` | 提供 `diesel_hikvision_dump`，需 SDK 为 `ON` 或原生 USB3 后端为 `ON` |
| `DIESEL_HIKVISION_NATIVE_USB3` | hikvision | `AUTO` | `ON`/`OFF`/`AUTO`；`AUTO` 找到 libusb-1.0 即 `ON`。`ON` 时编入 `u3v/{transport,control}` 与 `native_mvs_api`（无 MVS SDK 的 USB3 控制通道），`OFF` 时 USB3 走 MVS；依赖 `pkg-config libusb-1.0`，manifest 解压依赖 zlib |
| `DIESEL_BUILD_DRIVER_LIVOX` | livox | `OFF` | `OFF` 时驱动用 stub |
| `DIESEL_LIVOX_SDK_PROVIDER` / `LIVOX_SDK2_ROOT` | livox | `SYSTEM` / 空 | `PREBUILT` 时指向私有前缀 |
| `DIESEL_LIVOX_BUILD_TOOLS` | livox | `OFF` | 提供 `livox_dump` / `livox_config` / `lidar_up` |
| `DIESEL_INSTALL_POLKIT_RULE` | core | `OFF` | 安装 `diesel-net-helper` 的 polkit 免密规则 |

`DIESEL_PLATFORM_NET_HELPER`（helper 绝对路径）是**导出变量**而非输入选项，由
`find_package(diesel_platform_core)` 的 `Config.cmake` 给出；不要手写。

## 协议章节号引用规则

代码注释（`.cpp` / `.hpp` / `.h`）中出现的**任何** `§x.y` 协议章节号，必须先在
[docs/robolink_spec_pin.md](docs/robolink_spec_pin.md) 的对照表登记「协议行号 + 逐字摘录」；
**未登记的 § 不得出现在注释里**，写不出出处的数值只能写「暂定值 / 联调确认」。
协议升版时逐行复核登记表并更新其「最后核对时间」。区分方法：章节号前带文档名的
（如 `camera_config.md` §3.3）指本仓文档内部章节，不受此规则约束。
背景与当前欠账见 [decision.md](decision.md)「协议原文 vs 项目决策」。

## 当前 Agent State

M15_THREE_LAYER_DONE_SIGNED_OFF
（分支 `refactor/three-layer-architecture`，HEAD `1f6b6e7`，工作树干净）

- 状态：**2026-12-09 签收口径为 Issue #17 §五 六条验收全部 pass**（文末「三层重构验收」表
  #5/#6 至今未勾，两者不一致，以表格逐条状态为准），由 `verifier` 在自建构建目录独立核验，
  队长在干净目录逐条复跑。验收记录与欠账清单见 `decision.md` 的
  「2026-12-09 三层重构收尾」条目。
- 里程碑提交（自契约冻结起共 28 个提交，94 文件 +4186/−887）：
  - 契约冻结 `8e0915b`；`hal` → `adapted` 改名 `568be7f`；
  - Exchange 包 `5f0862d` / `eba18ef` / `4e60c27` / `4d85c66` / `bc0e1ca`；
  - 厂商码上移 `69cf39e` / `9f63b38` / `5e612a3`；Livox 复用 `49f0e82`；Hikvision 复用 `9a6c482`；
    三个查无实据的 MVS 码明确不收录、exchange 假码换真实值 `a0f061a`；
  - 契约修正 `15503fe`（§6.3 `time_info()`）/ `f106c52`（`kHostReceive` 归独立域）/
    `0dc4a5a`（`TimeInfo` 归属 frozen 为 `adapted` 基底）/ `6db0bd1`（四包基线）/
    `943b5c4`（验收 #2 参照物）/ `a76cb06`（补记里程碑）；
  - 基底与实现 `df10934`（`TimeDomain`/`TimeInfo`/`make_time_info`）/ `b548fa9`（`Source::time_info()`）；
  - 文档与 CI `e8989b7` / `dd00902` / `ef2dc6e` / `3e2e399` / `01c29ed`（`build-ros2` 打开 `WITH_ROS`）；
  - 留痕 `a004953` / `1f6b6e7`（收尾）；
  - 2026-12-10 审计修复 `f354410`（收敛 Livox 包头常量、删死代码分类）/ `7380388`（Livox 复用
    Adapted 常量与 `data_type`）/ `959bb15`（`RosSource` 析构解绑、异常安全、rosdep `condition`
    恒假修正）/ `a1208eb`（docs 同步改名）；
  - 2026-12-10 P0-2 收口（评审 `hxsdds` 提出）：`RosSource` 构造函数改 `private` + `friend`
    工厂，绕过绑定表直接构造的路子堵死；附编译期 `is_constructible` 断言；
  - 2026-12-10 P1 收口（评审 `hxsdds` 提出）：YUV422 / 10-12 位 Bayer 的 `mono8` 退化
    废除，改为 `read()` 返回 `kUnsupportedFormat` 且不发布；新增 5 条编码映射用例；
  - 2026-12-10 P2-4 收口（评审 `Fairy-Tales0212` 提出）：`BindingRegistry::unbind()`
    锁内只摘条目、锁外析构，堵死「设备析构在绑定表互斥锁内」；附可证伪用例
    `DirectUnbindDestroysDeviceOutsideBindingMutex`（修复前必失败）；
  - 2026-12-10 P2-9 调查（同评审提出）：实测 39 个提交 0 个落在 §6.6 现行 scope 词表内，
    词表实证过时（`hal` 已改名 `adapted`、7 项 0 提交）；按用户决定**不改写历史**，
    改为前向合规 + 向 `foray_docs` 提词表增补，详见 `decision.md`「提交规范缺口」。
- 当前用例数（无 ROS、Release，口径见「测试计数口径」）：**core 332（2 skipped）/ exchange 27 /
  hikvision 108 / livox 59**（`hikvision 108` 是 M16 时期、S4 之前的快照，S4 之后的现口径见上文
  M17 交付物「验收」：stub 198 / 原生 USB3 274；exchange `WITH_ROS=ON` 为 47）；四份 ctest 日志 `/opt/ros` 泄漏 0；`rclcpp` 在 Adapted 与两个驱动零命中；
  `.diesel-layer` 自契约起未变。**地板只升不降**，2 个 skip 按用例名认、不按 CTest 序号认。
- 未销账的欠账（不可因六条全绿而视为完成）：
  1. 两个驱动的**真实 SDK 构建与 HIL 必须在现场复跑**——`hal` → `adapted` 是破坏性改名，
     本机无 MVS SDK 与 Livox SDK2，本轮只有 stub/mock 证据；
  2. 三个 MVS 码 `kNullPointer` / `kImageNotComplete` / `kImagePartMissing` 查无实据，未收录，
     真返回时走默认分支 `kSdkError`（`vendor_code` 按位保真），拿到确凿数值再补；
  3. `exchange_ros` 消息类型映射仅最小实现且未冻结；
  4. `src/binding.cpp` 被 ipc 与 ros 各自编译一份，同进程双通道同时链接时绑定表不互通；
  5. CI 钉 clang-format 18.1.8 而本机 23.1.5，格式检查无法本地复现。
- 其它：M13 设备网络自举的实机 HIL 仍待现场授权；RoboLink 仅离线验收，未接真机；
  分支尚未 push，PR 待用户发起（2026-12-09 时点；该分支已于 2026-12-12 随 PR #18 以 squash
  `f09c0ff` 合入 `dev`，现随 PR #35 进 `main`）。

### USB3 分支 Agent State（`pref/usb3-vision-native`）

2026-12-12 审计修复轮结束：**16 个提交已提交并推送**（`f09c0ff..1c61858`），工作树干净；
PR #33 正文已按修复后事实重写，CI（run 48990260630）9 项全绿，review 请求已发给
`9isl` / `GKGK02` / `nlh350`。剩余动作 = 等评审与合并（`mergeState=BLOCKED`，
`REVIEW_REQUIRED`；作者不能自批）。

2026-12-14：PR #33 已合入 `dev`（合并提交 `d43577b`，2026-12-14T05:25:40Z），本分支收束；
其内容现随 PR #35（dev→main 首发合并）进 `main`。

- 分支定位：`git rebase dev`（基线 `f09c0ff`），PR 目标 `dev`；`dev` 已含三层重构（#18）。
- 计数：见「测试计数口径」末尾 USB3 表（默认 239/239、native OFF 198/198、ASan 239/239）。
- 验证与审计：四路独立审计 + 独立验证复跑，报告在 `.dsh-tmp/audit-r3/`（**不入库、不作为
  验收证据**）；审计结论与未修项已落 decision.md「PR #33 审计修复」与
  `docs/usb3_vision_native_plan.md` §7/§8。
- 未销账：S4 GVSP 取流、S5 韧性（拔插恢复/事件通道/心跳/多相机）；
  MVS 真链接机的 `mvs` 端到端；GigE 真机回归；多相机 HIL。
  （设备 manifest 区被固件重写一项目 2026-12-13 断电重连后 `--probe` 复验 EXIT=0，已销。）
- 技术债：见「M16 交付物」末的未验证项与 decision.md 同日条的「已知限制」段。

### USB3 S4 分支 Agent State（`feat/usb3-streaming`）

2026-12-13 S4 收尾：GVSP 取流已实机打通并完成 30 帧复验，`--probe` 真实取帧
EXIT=0；S4 提交链 7 个（`ee010f7` → `70a922c` → `1a3328a` → `46e5169` → `12225b0` →
`5abe366` → `484c95d`）已在本地，PR 待开（2026-12-13 时点；见下条）。

2026-12-14：S4 已随 PR #34（squash `6702113`）合入 `dev`；`dev` → `main` 的首次合并 PR #35
已开（头分支 `release/dev-to-main-20261214`，合并提交 `06cec48`），CI run 49231198045 九项
全绿；`mergeState=BLOCKED`（`REVIEW_REQUIRED`，需 1 人 review），剩余动作 = 等评审合并。

- 分支定位：接在 `pref/usb3-vision-native` 分支头 `73df980`（PR #33）之上，PR 目标
  `dev`；#33 未合入前本 PR 会带上它的提交，需以其为 base 或等待合入。改动面 =
  `u3v/stream.{hpp,cpp}`（新增）+
  `u3v/{transport,control}.*` + `native_mvs_api.*` + `camera_up.cpp` + CMake/测试。
- 计数：`build-s4` 274/274、`build-s4-native-off` 198/198；`build-s4-on` 的 2 条
  `PlatformDispatch` 失败为本机无 MVS 服务（基线 `73df980` 同样失败），非回归。
- 证据：`.dsh-tmp/hil-streaming/`（probe/grab30 日志、`uvsp_session_30f.log`、
  `uvsp_frame0.pgm`）；本地构建产物不入库。
- 未销账：S5 韧性（事件通道/拔插恢复/心跳/多相机/长跑）、GigE 真机回归、
  第二台主机权限路径、MVS 真链接机端到端。
- 技术债：见「M17 交付物」末的遗留 S5 与 decision.md 同日条。

## Before Snapshot

commit hash:   af2dd95（origin/dev，合并上游后）
branch:        feat/usb-cdc
modified files: 新增 `diesel/platform/link/` 头文件、`src/link/` 源码、`test/link/` 测试；
  CMakeLists 新增 link 库目标与 install；README/tree/plan/decision 增补 link 章节
risk level:    L1

## 模糊点与待确认项

- 本仓接口尚未冻结，任务清单为**方向性**的，落地顺序以 `foray_docs/algorithm_structure.md` §9 演进阶段为准
- 依赖的自研仓尚未建齐，跨仓任务需等对方 `README.md` 明确接口后再启动
- **ROS 适配层尚未开始**：`use_sim_time` 的映射已在文档中冻结，但 `/clock` 订阅与 `rclcpp` 适配留到后续单元
- **`package.xml` 的 `license` 字段**：2026-12-14 已落定 `Apache-2.0`（原为 `TODO`、待组织确认；现
  `LICENSE` 已入库、4 个 `package.xml` 已回填、`decision.md` 同日条目记录选型理由与替代方案），本项销账
- 参数系统暂不支持序列参数与变更回调；配置栈的数组/动态列表支持按需扩展
- 配置解析栈按计划在 core 内扩展（`config/`）；机器人 YAML 归 `diesel_robots`
- HAL 目标的驱动与 ROS 适配尚未开始，按 M2–M12 里程碑推进
- Livox SDK2 开发机默认装到 `~/.cache/diesel-platform-prefix/livox-sdk2`；
  实机镜像固定 `/opt/diesel/livox-sdk2`；版本由 `diesel_ws/.repos` pin
- 实机雷达为 **Livox Mid-360s**（dev_type 35，SN `ARMCP7D0030195`），
  IP `192.168.1.195`，主机 `br-lidar` `192.168.1.51`；HIL 已通过

## Vector Backend Status

Backend: Markdown
Status:  ready
Environment: 仓库内 Markdown 文档（无外部向量后端）
Index: 本仓 `README.md` / `tree.md` / `decision.md` / `docs/**`
Initialization: 2026-02-19
Commit: （首次提交）

## Acceptance Criteria

> 三层重构的验收判据以 [docs/architecture_layers.md](docs/architecture_layers.md)
> [§10 验收标准与证据要求](docs/architecture_layers.md) 的六条为准（Issue #17 §五），
> 逐条状态见下方「三层重构验收（Issue #17 §五）」。

- [x] 每个新增模块带独立可执行测试（M14 快照：core 308 个 + Hikvision 107 个 + Livox 45 个用例；
      当前计数见「测试计数口径」）
- [x] 核心库可脱离 ROS 独立构建、测试、安装，并可被下游 `find_package` 消费
- [x] Livox 驱动在无 SDK 环境用 stub/mock 构建并测试全绿
- [x] Livox 真实 SDK2 构建、ON 编译/链接与下游消费
- [x] Livox 实机读取：Mid-360s 点云 + IMU + PCD/PPM
- [x] 网络自举：probe/plan/rollback/nmcli 命令行断言覆盖，`diesel-net-helper`
      经 pkexec 实机生效（NM profile `diesel-enp0s31f6-slave` 持久）
- [x] 常规 / ASan+UBSan / TSan 三套构建全绿（core 308 + Hikvision 107 + Livox 45）
- [ ] 雷达网络自举 + 流式输出的实机 HIL（雷达恢复连接后跑 `diesel_lidar_up`）
- [ ] 本仓能独立 `colcon build`（需在 ROS 2 环境/CI 验证）
- [x] link 模块用例并入 core 测试目标（56 个 link 用例，全部在 `diesel_platform_tests` 内）
- [x] RoboLink v0.2 协议对齐（B5）：载荷长度 ≥ 最小长度、消息体校验、判活只认状态帧、
      控制安全闸默认关闭、HELLO 能力分支、SYSTEM_STATUS 放宽、黄金向量入仓
      （Release 308 项：306 通过 / 2 条控制闸放行用例按 B5-4 自检 skip / 0 失败，
      口径见 decision.md「测试计数口径」）
- [ ] RoboLink v0.2 与 MCU 固件逐字节对账 + 实机联调（对账前不向硬件发控制指令）
- [ ] CI 绿灯

### 三层重构验收（Issue #17 §五，判据见 [docs/architecture_layers.md](docs/architecture_layers.md) §10）

| # | 判据 | 状态 |
|---|---|---|
| 1 | 脱 ROS 构建：`env -u ROS_*` 下 `exchange_ipc` 及其依赖链构建 + ctest 全绿且用例数 > 0 | [x] 无 ROS 构建 exchange 11/11 通过，install 导出无 `/opt/ros` 路径 |
| 2 | 出口等价性：Fake 设备经 `Source` 与直调 `read()` 逐字段相等 | [x] `exchange_ipc` 出口等价性用例在 `eba18ef` |
| 3 | 时间语义不漂移：§8 对照表每条都有 gtest 或原文输出 | [x] `exchange_ros` 时间对照用例在 `4d85c66` |
| 4 | 单消费者契约：第二个 `Source` 返回 `kInvalidArgument` | [x] `eba18ef` |
| 5 | 可插拔可测：非 SDK 的 Fake Lower Driver 验证「加新链路不改 Adapted / Exchange」 | [ ] 待核验 |
| 6 | 不回归：core / livox / hikvision 三包计数与基线一致或增加，`.diesel-layer` 未变，`rclcpp` 未向下渗透 | [ ] hikvision 未跟进改名前无法判定 |

# 开发计划

## 任务列表

- [x] 2026-11-14：将PR #6频率查询修复移植到最新Diesel命名基线，增加异常诊断及边界mock测试
- [ ] 将本地修订提交并更新PR #6，重新触发远端CI（由用户操作）

- [x] 定义时间与时钟抽象（含 `use_sim_time` 语义）
- [x] 搭参数系统骨架（schema + 校验 + 热加载）
- [x] 定义 HAL 抽象接口（传感器 / 执行器 / 总线 / 设备生命周期）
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
  - 公共工厂 `driver::livox::make_lidar(const hal::LidarConfig&)`，公共头无 SDK 类型；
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
  USB3 只做可见性检测 + TODO；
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

## 测试计数口径

plan.md 与 decision.md 里出现的用例数一律按下表取值，**不要凭历史快照或 memory 抄数**。
数字全部来自 `integ-stable-3`（= 041bc50）在干净目录从零构建后实测：

| 包 | 项数 | 通过 | 跳过 | 失败 |
|---|---|---|---|---|
| `diesel_platform_core` | 308 | 306 | 2 | 0 |
| `diesel_platform_driver_hikvision` | 107 | 107 | 0 | 0 |
| `diesel_platform_driver_livox` | 45 | 45 | 0 | 0 |

三个限定词缺一不可，引用时必须一起写：

1. **Release**：core 的 Debug 构建是 307 项，少的那 1 项是
   `src/diesel_platform_core/test/hal/frame_pool_test.cpp` 里 `#if defined(NDEBUG)` 分支——
   Release 跑 2 条 `NonSharedOwner*` 用例，Debug 跑 1 条 `FramePoolDeathTest.NonSharedOwnerTripsAssertion`。
   因此**正式计数一律以 Release 为准**，Debug 只作本地快速验证，不写进正式计数位；
2. **stub 后端**：Hikvision 与 Livox 因为没有真机（MVS SDK / Livox SDK2 只在本机装了
   fake/stub），驱动用例跑的是 stub 后端；真机 HIL 见「待 HIL」条目，不在这里计数；
3. **until-fail:10**：数字取自 `ctest -j8 --repeat until-fail:10` 的重复执行；core 的
   2 项跳过来自 B5-4「控制闸放行用例在 Release 下自检跳过」，是设计行为，不是失败。

复现命令（三条各自独立）：

```bash
cmake -S src/diesel_platform_core -B b/core -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=inst -DDIESEL_PLATFORM_BUILD_TESTS=ON
cmake --build b/core -j8 && (cd b/core && ctest -j8 --repeat until-fail:10)

cmake -S src/diesel_platform_driver_hikvision -B b/hik -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH=$PWD/inst -DDIESEL_MVS_ROOT=<MVS SDK> \
      -DDIESEL_MVS_PROVIDER=PREBUILT -DDIESEL_PLATFORM_BUILD_TESTS=ON
cmake --build b/hik -j8 && (cd b/hik && ctest -j8 --repeat until-fail:10)

cmake -S src/diesel_platform_driver_livox -B b/livox -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH=$PWD/inst -DDIESEL_PLATFORM_BUILD_TESTS=ON
cmake --build b/livox -j8 && (cd b/livox && ctest -j8 --repeat until-fail:10)
```

历史里程碑段落里的小节数（M6+ 的「163 个」、M12 的「21 个 link 用例」、M13 的「平台 178 /
Hikvision 88 / Livox 36」等）是**当时**的快照，保留原文以记录演进；引用当前数字只看本表。

## 构建选项速查

三包支持的 CMake 选项（未列出的可变项视为内部实现，不作为对外契约）：

| 选项 | 包 | 默认 | 说明 |
|---|---|---|---|
| `DIESEL_PLATFORM_BUILD_TESTS` | 三包 | `ON` | 关掉可省掉编译测试与 gtest 依赖 |
| `DIESEL_BUILD_DRIVER_HIKVISION` | hikvision | `OFF` | `OFF` 时驱动用 stub，`open()` 返回 `kSdkUnavailable` |
| `DIESEL_MVS_PROVIDER` / `DIESEL_MVS_ROOT` | hikvision | `SYSTEM` / 空 | `PREBUILT` 时必须给 `DIESEL_MVS_ROOT` |
| `DIESEL_HIKVISION_BUILD_TOOLS` | hikvision | `OFF` | 提供 `diesel_hikvision_dump`，需 SDK 为 `ON` |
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

M14_LAYOUT_REFACTOR_DONE + HOST_LINK_V02_OFFLINE_TESTED + B3_CONFIG_HARDENED
（目录规范化完成；配置栈与容器批次 B3 已合入 `fix/b3-config`；当前三包用例数为
core 308 / hikvision 107 / livox 59（Issue #11 修复 + 返工新增 14 条用例：control_await 8 → 13、async_control 4 → 5），
口径见下方「测试计数口径」；M13 设备网络自举的
实机 HIL 仍待现场授权；RoboLink 仅离线验收，未接真机）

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
- **`package.xml` 的 `license` 字段为 `TODO`**，需组织确认许可证后填写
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

- [x] 每个新增模块带独立可执行测试（core 308 个 + Hikvision 107 个 + Livox 45 个用例）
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

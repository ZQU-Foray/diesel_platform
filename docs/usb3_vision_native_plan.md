# USB3 Vision 控制与 GVSP 取流脱离 MVS SDK：优化与落地计划

> 承接 [issue #22](https://github.com/ZQU-Foray/diesel_platform/issues/22) 与
> [issue #19](https://github.com/ZQU-Foray/diesel_platform/issues/19)。
> 分支：S0–S3 为 `pref/usb3-vision-native`（PR #33，基线 `f09c0ff`）；S4 为
> `feat/usb3-streaming`（续在 PR #33 头 `73df980` 之上，#33 合入前以其为 base）。
> PR 目标分支均为 `dev`。
>
> **状态（2026-12-13）**：S0–S4 已完成；S5 显式挂起。逐条验收记录见 §8。

## 1. 目标

在**不安装、不链接 Hikvision MVS SDK** 的前提下，用 libusb 打通 MV-CS016-10UC 的
USB3 Vision 控制通道与 GVSP 取流，并接入现有 `detail::MvsApi` 抽象。S0–S3 负责
控制通道（枚举、manifest/GenICam、节点读写），S4 负责取流（SIRM 协商、UVSP 帧组装、
`start_grabbing()` / `get_frame()`），2026-12-13 已实机落地。

## 2. 范围

| 阶段 | 内容 | 状态（2026-12-13） |
|---|---|---|
| S0 | udev 规则、安装路径、权限不足的可执行提示（#19） | 完成 |
| S1 | U3V 控制核心：枚举/open/claim/release、U3VCP 组帧、READ/WRITE、ACK 校验、重试、ABRM | 完成 |
| S2 | manifest ZIP + GenICam XML + 节点树 + 类型感知读写 + Gain/Exposure/FrameRate 语义 | 完成 |
| S3 | 驱动集成：`NativeMvsApi` + 后端选择 + `camera_up --transport usb3` 打通控制通道 | 完成 |
| S4 | GVSP 取流：SIRM 协商、UVSP 帧组装、8 bit 像素格式、帧率/丢包统计 | 完成（2026-12-13，见 §8） |
| S5 | 拔插恢复、事件通道、心跳、多相机、DMA 大缓冲 | 未做，仅记录欠账（§7） |

## 3. 复核方式（可复现）

协议事实用两个独立实现交叉复核：t1 纯 libusb 探针（28 检查点）与 t2 独立重写
（44 检查点）。两者都在本机临时目录完成、未入库；结论已由仓库内离线单测
（`u3v_tests` 等）与 §8 的命令复现（CI 没有相机，HIL 结论单独记账）。

实测基线：manifest ZIP `73c9bee3…aa7e7c`（100,375 B）、GenICam XML
`fbe0348b…2f6a`（1,119,900 B）、解出 1685 个节点。

移植原则：以 t1/t2 的**事实**为准，代码按本仓规范重写；t1 报告里的两处错误
（ACK status 在 offset 4 而非 6；SBRM hexdump 与 log 不符）不得沿用。

## 4. 分层与文件映射

新增内部目录 `src/hikvision/u3v/`（`src/` 私有头，不进 `include/`）；表中
`native_mvs_api.{hpp,cpp}` 与 `usb3_permissions.{hpp,cpp}` 实际位于 `src/hikvision/`，
不在 `u3v/` 下——前者是 `MvsApi` 适配层，后者是权限判定的纯函数，都不属于 U3V 协议栈：

| 文件 | 职责 | 依赖 | 归属 |
|---|---|---|---|
| `register_io.hpp` | `RegisterIo` 抽象：64 位地址读/写，控制通道唯一接缝 | 无 | 已冻结（本计划） |
| `protocol.{hpp,cpp}` | 12 B U3VCP 组帧/解帧、命令/状态码、ACK id 校验、分块、请求 id | 无 | S1 |
| `abrm.{hpp,cpp}` | ABRM 字段表（ModelName/Serial/manifest 地址/SBRM/HeartbeatTimeout…） | `register_io` | S1 |
| `transport.{hpp,cpp}` | libusb 枚举/claim/release（控制/数据/事件接口）、bulk 事务、取流通道 `StreamEndpoint`、重试与超时、`LibusbRegisterIo` | libusb | S1 / S4 |
| `control.{hpp,cpp}` | `U3vControl` 门面：枚举 → open（控制/取流模式）→ ABRM；交出寄存器与取流端点接缝 | 上三者 | S1 / S4 |
| `stream.{hpp,cpp}` | SIRM 协商、UVSP leader/trailer 解析、帧组装、`UvspSession` 起停流（**不依赖 libusb**） | `register_io` + `StreamEndpoint` | S4 |
| `zip.{hpp,cpp}` | ZIP 目录解析 + raw deflate（zlib inflate，`windowBits=-15`） | zlib | S2 |
| `xml.{hpp,cpp}` | 够用级 XML 解析（跳过注释/PI、实体、属性），不引第三方 | 无 | S2 |
| `features.{hpp,cpp}` | 由 XML 构节点树：类型、地址链（指针→struct 偏移）、枚举、量程、Converter | `xml` | S2 |
| `nodes.{hpp,cpp}` | `NodeAccess`：按名字类型感知读写 + 写后读回重试 | `features`+`register_io` | S2 |
| `manifest.{hpp,cpp}` | 0x60000 表（count/entry@+8/address@+0x10/size@+0x18/hash@+0x20）→ 取 ZIP → 校验 | `zip` | S2 |
| `native_mvs_api.{hpp,cpp}` | `NativeMvsApi`：把 U3V 控制与取流能力适配成 `MvsApi`；`start_grabbing()` / `get_frame()` 实装，10/12 bit 打包格式明确拒绝 | 上各层 | S3 / S4 |
| `usb3_permissions.{hpp,cpp}` | 纯函数：设备节点权限判定 + 修复提示文案（udev 规则路径/命令） | 无 | S0 |

构建归属（`CMakeLists.txt`，由 lead 统一维护）：

- `diesel_hikvision_core_objects`：protocol/abrm/stream/manifest/zip/xml/features/nodes +
  `usb3_permissions`（**不含 libusb**，可离线单测、可在 CI 无 libusb 时编译）。
- `diesel_hikvision_backend_objects`：transport/control/native_mvs_api（**仅当
  `DIESEL_HIKVISION_NATIVE_USB3=ON`**）。
- 依赖新增：`zlib`（core）、`libusb-1.0`（backend，`pkg-config` 探测）。
  `DIESEL_HIKVISION_NATIVE_USB3` 默认 `AUTO`：找到 libusb 即 ON，否则 OFF 并打印提示。
  理由记入 `decision.md`：USB3 Vision 必须直接访问 U3V 协议，无 libusb 无法实现，
  且它比 MVS SDK 小两个量级、可静态/动态链接、无需 root 安装。

## 5. 阶段验收（S0–S3，对应 issue 验收项，2026-12-12 全部通过；S4 见 §8）

S0：

1. 规则文件 `data/udev/99-diesel-usb3vision.rules`：`idVendor=2bdf`，`MODE="0660"`，
   `GROUP="plugdev"`，不夺走 MVS 规则已匹配设备的写权限。
2. `cmake --install` 安装到 `share/diesel/udev/`，文档给 `sudo install -m 644 … /etc/udev/rules.d/`
   与 `udevadm control --reload-rules && udevadm trigger` 两条离线步骤。
3. 无规则时 `camera_up --transport usb3` 报错含：设备节点路径、所需规则文件名与命令。
4. 文档同批提交：`docs/driver_deployment.md`、`docs/driver_hikvision.md`、`README.md`
   （「设备网络自举」→「设备自举」），`tree.md` 记新目录。

**结论（S0，PASS）**：规则文件在 `data/udev/99-diesel-usb3vision.rules`，`cmake --install`
后与 `share/diesel/udev/` 下的副本逐字节一致；提示文案由 `usb3_permissions` 纯函数生成，
三种情形（可写 / 组可写且用户在组 / root-only）均有单测；四处文档同批更新。

S1：

1. 识别 `2bdf:0001` + IAD interface class 5（USB3 Vision），打印 model/serial（ABRM）。
2. `GET_INFO`/ABRM 4 个关键字段；未知命令返回 `0x8003` 且不崩。
3. 1000 次 `READ 0x100000+` 0 失败（含 1024/1500 B）。
4. ACK id 错配 → 丢弃并重试，上层看到成功。
5. 反向端点（OUT 收到 CM D）被拒绝并报错。
6. 单次 `READ` 不再设 2048 B 硬上限：收帧按 12 B 帧头声明的 payload 长度收满；
   2048/2060 B 单次读真机通过，≥4096 B 设备不回应但链路自行恢复。
7. 离线单测：组帧 golden bytes（12 B 头、READ/WRITE payload）、status 分类、
   分块边界、ACK id 错配重试、超时重试次数上限。

**结论（S1，PASS）**：真机 1000 次 READ 0 失败（90 ms，1024 B）；2048/2060 B 单次读
通过，≥4096 B 设备不回应后链路自行恢复（旧「READ ≥2048 B 必 wedge、需拔插」结论
是主机接收缓冲 2048 B 小于 ACK 帧 12+payload 导致的误诊）；1500 B 是 `read()` 的
分片/时延策略而非设备上限；反向端点、ACK id 错配、PENDING、超时重试与恢复判定
均有离线用例，`u3v_tests` 全绿。

S2：

1. 实机取 manifest → ZIP → 解出的 XML，SHA-256 与基线一致。
2. 7 个节点（GainRaw/ExposureTime/FrameRate/Width/Height/PixelFormat/TriggerMode）
   写后读回一致；测完恢复原值；非法地址读错误可读。
3. IntReg 绝不被 float 位型写入（类型检查单测）。
4. Gain dB ↔ GainRaw 双向换算单测（含钳位、舍入）。
5. 写后读回：250–400 ms 重试、20 轮一致。
6. 离线单测：ZIP（stored+deflate）、XML（注释/嵌套/枚举）、地址链、节点类型、
   量程、非法 XML 报错不崩。

**结论（S2，PASS）**：manifest 100,375 B（sha256 `73c9bee3…aa7e7c`）与 GenICam XML
1,119,900 B（sha256 `fbe0348b…2f6a`）与基线一致，解出 1685 个节点；7 个目标节点 20 轮
写后读回 ≤7 ms 并恢复原值；Gain dB↔raw、类型检查、ZIP/XML 异常路径均有离线用例。

S3：

1. 无 MVS 时：`camera_up --transport usb3 --serial DB2967158 --probe` 能 open、
   打印 info（model/serial/transport=usb3）。
2. `apply_config()` 通过（Gain/Exposure/FrameRate/宽高/像素格式/触发模式），
   失败时错误含节点名与期望值。
3. `start()` 返回 `kNotSupported`，文案含「GVSP 取流未实现（S4）」；状态机不进入
   streaming、不崩溃、不假装成功（S3 时点的约定；S4 已改为实装，见 §8）。
4. 现有 mock 单测全绿（core 测试不链 SDK、不 include MVS 头）。
5. 离线：用伪 `RegisterIo` + 仓库内小 XML fixture 驱动 `NativeMvsApi`，
   覆盖 open/apply_config/start 三条路径（无硬件可回归）。
6. 运行时回退：设置 `DIESEL_HIKVISION_USB3_BACKEND=mvs` 时 USB3 交回 MVS 后端；
   默认（不设置）由原生后端接管，值大小写不敏感。

**结论（S3，PASS）**：`camera_up --transport usb3 --serial DB2967158 --probe` 退出码 0，
打印 model/serial/transport 与 S4 文案；`start()` 返回 `kNotSupported`、状态保持
`kOpen`；`apply_config()` 逐项生效；注入式 `native_tests`、`backend_tests` 全绿
（计数见 PR #33 正文），钉住分派语义（`kUsb3`→原生、`kGigE`→MVS/stub、`kAny` 合并）
与环境变量回退。

## 6. 并行 DAG

```
S0 udev/权限 ─────────────┐
S1 protocol/transport ────┤
S2 manifest/GenICam ──────┤→ S3 集成（依赖 S1+S2）→ 独立验证 ┐
                          │                                  ├→ 修复 → 文档收尾
                          └────────────────────→ 独立审计 ───┘
```

写作用域互斥：S0 写 `data/udev`、`usb3_permissions`、`camera_up.cpp`、文档；
S1 写 `u3v/{protocol,abrm,transport,control}`；S2 写 `u3v/{zip,xml,features,nodes,manifest}`；
S3 写 `native_mvs_api` 与 `camera_public_factory.cpp`；S4 单开分支 `feat/usb3-streaming`，
写 `u3v/stream.*`、`u3v/{transport,control}`、`native_mvs_api.*`、`camera_up.cpp` 与测试；
`CMakeLists.txt` 只由 lead 改。

## 7. 风险与欠账

- **单次大读（≥4096 B）设备不回应**：真机复核表明旧结论「READ ≥2048 B 必 wedge、
  需物理拔插」是主机接收缓冲只有 2048 B、小于 ACK 帧（12+payload）导致的尾部字节
  滞留端点失步，不是设备硬限制；现收帧改为「先收 12 B 头、再按头里声明的长度收满」，
  2048/2060 B 单次读通过，≥4096 B 设备不回应但链路自行恢复。生产路径仍按 1500 B
  分片（`kSingleReadLimit`）是**时延策略**（单事务更可控），不是设备上限。
- 真机 HIL 结论依赖当下插着的相机（MV-CS016-10UC `DB2967158`；S0–S3 为 Bus 004 Dev 007，
  S4 复验为 Bus 004 Dev 008）；**CI 永远没有相机**，所以协议/语义层由离线单测覆盖，
  HIL 结论单独记账（§8）。换一台主机或另一台相机的复跑未做。
- S4 取流有三条设备侧硬约束：SI 参数须按设备 `RequiredPayloadSize` 与主机 16 KiB 上限
  协商后写回（16 KiB × 94 + 15104）、起流顺序必须是 Stop→Start→写 SI→`Control=1`、
  起流路径不得再清数据端点 `0x83` 的 halt。踩中任一条都表现为 bulk 超时，细节与真机证据
  见 §8。
- SBRM 布局与 U3V 1.0 不符（以实测为准）；事件通道 `0x82`、心跳/会话、拔插恢复、
  多相机、DMA 大缓冲均未实现或未验证（S5）。
- 时间戳语义（设备时基换算、PTP）、GigE 路径回归、Windows 构建未覆盖。
- 已知技术债（审计共 21 条 P2，下列 8 条与 USB3 直接相关）：`FloatReg` 缺 `register_type` 门；
  `plan_usb3_open` 返回码与头注释不符；未知节点占位文案自相矛盾；
  `mvs_nodes.cpp` 的可选节点写入失败仍写 stderr（该文件不在本 PR 变更内，属既存欠账；
  USB3 路径的 stderr 输出已删除）；PENDING 超时未按 payload 缩放；wedge 诊断只统计接收
  超时（写失败/设备错误不计入）；ZIP data descriptor / EOCD 无 fixture；
  `apply_config` 无回滚。

## 8. 验收记录（2026-12-13）

环境：Ubuntu 22.04（内核 6.8.0）、GCC 11.4、CMake 3.22.1、libusb 1.0.25、zlib 1.2.11；相机
MV-CS016-10UC（`2bdf:0001`，S/N `DB2967158`，固件 `V4.5.3 251219 1723896`）。S0–S3 记录时
枚举为 Bus 004 Dev 007；2026-12-13 S4 复验为 Bus 004 Dev 008（USB3 super speed）。

构建与单测：

- S0–S3（2026-12-12，默认 `DIESEL_HIKVISION_NATIVE_USB3=AUTO→ON`）：`ctest` 全绿（`AUTO→ON`
  与显式 `=OFF` 两种构建；分组计数见 PR #33 正文）；clang-format `--dry-run --Werror`
  全绿；colcon 4 包构建 rc=0；`ldd` 无 MVS 库，core 测试源码无 MVS 头。
- S4（2026-12-13）：`build-s4`（`DIESEL_BUILD_DRIVER_HIKVISION=OFF`、
  `DIESEL_HIKVISION_NATIVE_USB3=ON`）**274/274**；
  `build-s4-native-off`（`NATIVE_USB3=OFF`）**198/198**；`build-s4-on`（真 MVS SDK）
  **271/273**，仅 `PlatformDispatch.HandlesStayOnCreatingBackend` 与
  `PlatformDispatch.RoutesUsb3AndGigEToDifferentBackends` 失败
  （`MV_CC_EnumDevicesEx2` 报 `0x8000000C = MV_E_LOAD_LIBRARY`，本机无 MVS 运行库），
  基线 `73df980` 同样失败，判为环境限制非回归。dir-layout / layer-gate exit 0；格式门禁在 `484c95d` 补跑后 exit
  0——S4 新增的 `u3v/stream.cpp` 与 `test/hikvision/u3v_stream_test.cpp` 提交时尚未纳入整仓
  格式化（69 处违规），该提交仅做格式化，补跑后 `build-s4` 仍 274/274。

复跑命令：
`cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure`
（native OFF 追加 `-DDIESEL_HIKVISION_NATIVE_USB3=OFF`）。

### Issue #22（USB3 Vision 控制通道脱离 MVS）

| 阶段 | 验收要点 | 结论 | 证据 |
|---|---|---|---|
| S0 | udev 规则、安装路径、可执行权限提示 | PASS | `usb3_permissions` 用例全绿；安装树逐字节一致 |
| S1 | 枚举 / 组帧 / ACK / ABRM / 分片 / 大读恢复 | PASS | HIL 检查点全过；1000 READ 0 失败；2048/2060 B 单次读通过 |
| S2 | manifest / ZIP / XML / 节点语义与换算 | PASS | 哈希与基线一致；1685 节点；七节点 20 轮 ≤7 ms |
| S3 | `NativeMvsApi` + 后端分派 + `camera_up --transport usb3` | PASS | `--probe` EXIT=0；`start()` kNotSupported 且状态不变 |
| S4 | GVSP 取流：SIRM 协商、UVSP 帧组装、像素格式、帧率/丢包统计 | PASS（2026-12-13） | `--probe` EXIT=0；30 帧 1440x1080 BayerRG8 / 约 49.5 Hz / 0 丢帧；274、198 单测全绿；leader 时间戳已取出，设备无 tick 频率节点、时基换算留 S5 |
| S5 | 拔插恢复 / 事件 / 心跳 / 多相机 / DMA | 未做（挂起） | 只记欠账，见 §7 |

S4 已于 2026-12-13 落地：`start_grabbing()` 建立 `UvspSession`，按设备载荷要求与主机
16 KiB 上限协商 SI 后起流；`get_frame()` 交付 8 bit/pixel 的 Mono8/Bayer 帧；10/12 bit
打包格式明确返回 `kNotSupported`。实现结构、关键顺序、实测数据与踩坑见下节。

### S4（GVSP 取流，2026-12-13 已落地）

#### 实现结构

- 协议层 `u3v/stream.{hpp,cpp}`（进 `core_objects`，不依赖 libusb）：
  - `compute_si_parameters()`：把设备 RequiredPayload/Leader/Trailer 与主机单次上限
    （16 KiB）按 alignment 裁剪对齐，产出 PayloadSize/PayloadCount/Transfer1/Transfer2/
    MaxLeader/MaxTrailer；
  - `parse_uvsp_leader/trailer()`：16 B UVSP 包头 + leader 52 B + trailer 32 B；
  - `UvspFrameReader`：leader → N 个 payload 块 + 末块 → trailer，按协商长度收满，
    magic/长度不符视为失步；
  - `UvspSession`：读 SBRM/SIRM、起流/停流、回滚，只依赖 `RegisterIo` + `StreamEndpoint`。
- 传输层 `u3v/transport.*`：`ChannelMode{kControlOnly,kStreaming}`、
  `StreamEndpoint`（data_endpoint/receive_data/clear_data_halt）、
  `BulkChannel::stream_endpoint()`；`open_libusb_channel(bus,address)` 原签名保留，
  新增带 mode 重载。`kStreaming` claim 控制 iface0 与数据 iface2（事件 iface1 尽力而为，
  失败不阻塞取流），并在**打开时**清一次全部 bulk 端点 halt；此后再清 halt 只允许出现在
  `stop()` / `rollback()` / 失步恢复（magic 或长度不符）路径。`u3v/control.*` 的
  `open*()` 接受 mode。
- 适配层 `native_mvs_api.*`：`open_real()` 先按 `kStreaming` 打开，无数据接口回退
  control-only；`start_grabbing()`/`stop_grabbing()`/`get_frame()` 实装，leader 的
  `frame_id`/`timestamp`/宽高映射到 `Frame`（`timestamp` 落到 `device_ticks`；
  `device_time_ns` 因设备无 tick 频率节点仍为 0，帧记 `host_receive`）；`camera_up
  --transport usb3 --frames N` 共用 GigE 取帧循环，`--probe` 真取一帧。
- 帧缓冲：`NativeMvsApi` 用内部 spare 帧池组装整帧（`FrameView`），`camera.cpp` 再拷进
  `FramePool` 槽位交付；不是 `FramePool` 直接出帧。
- 构建归属：`NATIVE_USB3=OFF` 时 `transport` / `control` / `native_mvs_api` 由 CMake 从
  目标源列表裁掉（`stream.*` 仍编入 `diesel_hikvision_core_objects`），不是 `#if`。
- 测试 `test/hikvision/u3v_stream_test.cpp`：35 条离线用例，`FakeStreamEndpoint` 注入，
  覆盖 SI 协商、UVSP 解析、帧组装/超时/失步、会话顺序、Native 适配。

#### 关键顺序与设备协商

1. 读 SBRM（ABRM+`0x1d8`，本机 `0x50000`）→ 读 SIRM（SBRM+`0x20`，本机 `0x62000`）。
2. 读 SIRM Info `0x00`、RequiredPayload `0x08`、RequiredLeader `0x10`、
   RequiredTrailer `0x14`；本机 RequiredPayload=1,555,200、leader=52、trailer=32。
3. 写 `AcquisitionStop=1`（`0x00030808`）清上一次会话残留；再写
   `AcquisitionStart=1`（`0x00030804`）。
4. 依次写 SI：MaxLeader `0x18`=52、PayloadSize `0x1C`=16384、
   PayloadCount `0x20`=94、Transfer1 `0x24`=15104、Transfer2 `0x28`=0、
   MaxTrailer `0x2C`=32（整帧 `16384×94+15104=1,555,200 B`）。其中设备只给整帧载荷、
   leader/trailer 与对齐要求；16384 是主机单次 bulk IN 上限（16 KiB），94 与末块 15104
   由该上限对 1,555,200 B 切分得出。
5. 写 SIRM `Control=1`（`0x04`）→ 从 `0x83` 收 UVSP 流；停止时 `AcquisitionStop=1`
   + `Control=0` + 清数据端点 halt。

顺序不能换：先写 SI 或先 `Control=1` 都会 `LIBUSB_ERROR_TIMEOUT`；`Stop` 必须最先，
用来清掉上一次会话遗留的流。

#### 实测数据

- `--probe` EXIT=0（日志 `.dsh-tmp/hil-streaming/probe_run1.log`、`probe_run2.log`）。
- 30 帧：`1440x1080 stride=1440`、BayerRG8、`seq=1..30`、`dev_no=0..29` 单调；
  平均 **约 49.5 Hz**（两轮 49.54 / 49.55 Hz，29 帧 / 0.585 s）；统计
  `收 31 帧 / 交付 30 / 丢弃 0 / 超时 0 / SDK 错误 3 / 字节 48211200 / 重连 0`；
  WALL 0.75 s（含 open+close）。日志
  `.dsh-tmp/hil-streaming/grab30_run1.log|grab30_run2.log`。
- 连续 4 次会话（probe / grab30 / probe / grab30）全部 EXIT=0，无需重插，证明
  `stop()` 后可再次 `start()`；团队复验另跑 8 次会话（`*_s4_run*.log`）同样全 EXIT=0。
- 库层证据 `.dsh-tmp/hil-streaming/uvsp_session_30f.log`
  （`ok_frames=30 monotonic_timestamp=yes`）+ `uvsp_frame0.pgm`。
- `SDK 错误 3` 不在取流路径：`camera.cpp` 的 `configure_locked()` 调
  `query_tick_frequency()`，依次尝试 `GevTimestampTickFrequency` /
  `TimestampTickFrequency` / `DeviceTicksFrequency` 三个节点；本机设备 XML 没有 tick
  频率节点，三次读取各记一条错误，故 probe 与 grab 都稳定为 3。`apply_config` 的
  optional 节点实测 0 条错误；基线 `73df980` 同样稳定 3 条，属既有诊断口径，不是 S4
  引入（`最后一次 SDK 错误码: 0x00000000`）。
- 设备时间戳只取出未换算（已知缺口）：leader 的 `timestamp` 单调、相邻帧差
  ≈2,018,880–2,018,922 tick（换算约 100 MHz，属推断——设备未上报频率），已映射到 `Frame::device_ticks`；但设备 XML
  无 tick 频率节点，`device_tick_frequency_hz=0`、`device_time_ns=0`、帧 `sync` 恒为
  `host_receive`。要真设备时间需补 tick 频率来源或从相邻帧差分估频，留 S5
  （`.dsh-tmp/hil-streaming/tscheck30_run1.log`）。
- 重启会话的已知行为：`stop()` 不排空帧池，紧接着 `start()` 可能先交付 1 帧上一会话的
  帧（实测 `dev_no=10` 即此现象），随后设备帧号从 0 重新计数；影响低，是否在 `start()`
  清池留 S5 权衡。
- 像素格式：设备实际上报 `0x01080009 = PFNC BayerRG8`（不是交接文档的 Mono8
  `0x01080001`）。支持 8 bit/pixel 的 Mono8 `0x01080001` 与 BayerGR8/RG8/GB8/BG8
  `0x01080008/09/0A/0B`；10/12 bit 打包格式返回 `kNotSupported`。

#### 失败现象与规避

| 触发 | 现象 | 规避 |
|---|---|---|
| 把 SI 改成 1 MiB 单包 | bulk 读超时，设备不收 | 按设备 `RequiredPayloadSize=1,555,200` 切 16 KiB × 94 + 15104 写回 |
| 先写 SI / 先 `Control=1`，或漏 `AcquisitionStop` | `LIBUSB_ERROR_TIMEOUT` | Stop → Start → SI → `Control=1` |
| `AcquisitionStart` 后、`Control=1` 前再 `clear_halt(0x83)` | 相机彻底不出流：`frame 0 leader rc=-7`、`ok=0/20`（`.dsh-tmp/s4/grab4.cpp`） | halt 只在打开通道时清一次；起流路径禁止再清，`stop()`/`rollback()` 里清安全；失步恢复的 mid-stream 清未验证（S5） |
| 按 Mono8 解释 BayerRG8 | 不报错，颜色信息丢失 | 以 leader 的 PFNC 码为准，保留 `pixel_format` |

#### 遗留到 S5

- 事件通道 iface1 IN `0x82`（设备/流事件、时间戳同步）未接；
- 设备时基换算：补 tick 频率来源（设备节点 / Wireshark 解码）或从相邻帧差分估频；
- 重启会话是否在 `start()` 清空上一会话残留帧（当前 `stop()` 不排空帧池）；
- 失步恢复路径里 mid-stream `clear_data_halt()` 的副作用未验证（`open` 时清已证安全，
  `AcquisitionStart` 后清已证会让相机停流）；若它停流，后续只会 `kTimeout`，S5 验证或
  改为不清 halt 重建会话；
- 错误码跨后端语义：原生运行期遇到不支持的 PFNC 返回 `kNotSupported`，MVS 配置期
  返回 `kUnsupportedFormat`，同一类失败在两后端错误码不同，S5 统一；
- 拔插恢复与重枚举（当前重连计数恒 0，掉线只报错）；
- 心跳/会话保活、多相机并发、长跑稳定性（本轮 30 帧 ×4 会话）；
- GigE 真机回归、第二台主机权限路径、MVS 真链接机端到端；
- 设备 manifest 区被固件重写的观察项（2026-12-13 断电重连后 `--probe` 已复验
  EXIT=0，仍留作 S5 韧性观察）。

### Issue #19（USB3 相机普通用户可访问）

| 需求 | 结论 | 证据 |
|---|---|---|
| 不装 MVS、普通用户可打开并读写节点 | PASS | 节点 `root:plugdev 0660`、当前用户在 `plugdev` 且可写；`--probe` EXIT=0 |
| 权限不足时给出具体修复步骤 | PASS | `usb3_permissions` 三情形单测；提示含节点、规则名、两条命令 |
| 规则与文档同批、`tree.md` / `decision.md` 留痕 | PASS | README / `driver_deployment` / `driver_hikvision` / `tree.md` / `decision.md` 同批更新 |
| 与 MVS 规则共存且不夺权 | PASS | 本仓规则只设 `MODE` / `GROUP`，不写 `OWNER` / `SYMLINK` / `ENV` |

未验证项：另一台主机 / 另一台相机复跑 HIL、Windows 构建、GigE 与原生通道同机长时并存。

**复验记录（2026-12-13 10:09）**：审计会话后段设备 manifest 区被固件改写导致
`--probe` 曾报 EXIT=5（代码无写该区域路径，旧版二进制同样失败）。物理断电重连后
相机重新枚举为 `Bus 004 Device 008`，`diesel_hikvision_up --transport usb3
--serial DB2967158 --probe` 再次 **EXIT=0**（manifest→ZIP→XML→节点链路完整）。该
现象判为设备侧固件行为，记为 S5 韧性观察项：现场遇到 EXIT=5 先断电重连，再排查。

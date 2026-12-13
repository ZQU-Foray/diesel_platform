# USB3 Vision 控制通道脱离 MVS SDK：优化与落地计划

> 承接 [issue #22](https://github.com/ZQU-Foray/diesel_platform/issues/22) 与
> [issue #19](https://github.com/ZQU-Foray/diesel_platform/issues/19)。
> 分支：`pref/usb3-vision-native`，已 rebase 到 `dev`（基线 `f09c0ff`）；PR #33
> 的目标分支为 `dev`。
>
> **状态（2026-12-12）**：S0–S3 已完成；S4/S5 显式挂起。逐条验收记录见 §8。

## 1. 目标

在**不安装、不链接 Hikvision MVS SDK** 的前提下，用 libusb 打通 MV-CS016-10UC 的
USB3 Vision 控制通道，并把它接入现有 `detail::MvsApi` 抽象；取流（GVSP）本轮不做，
`start()` 返回可读错误，绝不伪装成功。

## 2. 范围

| 阶段 | 内容 | 状态（2026-12-12） |
|---|---|---|
| S0 | udev 规则、安装路径、权限不足的可执行提示（#19） | 完成 |
| S1 | U3V 控制核心：枚举/open/claim/release、U3VCP 组帧、READ/WRITE、ACK 校验、重试、ABRM | 完成 |
| S2 | manifest ZIP + GenICam XML + 节点树 + 类型感知读写 + Gain/Exposure/FrameRate 语义 | 完成 |
| S3 | 驱动集成：`NativeMvsApi` + 后端选择 + `camera_up --transport usb3` 打通控制通道 | 完成 |
| S4 | GVSP 取流（含帧率、时间戳、丢包统计） | 未做，挂起待单开 PR |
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
| `transport.{hpp,cpp}` | libusb 枚举/claim/release、bulk 事务、重试与超时、wedge 防护、`LibusbRegisterIo` | libusb | S1 |
| `control.{hpp,cpp}` | `U3vControl` 门面：枚举 → open → ABRM；`register_io()` 交出寄存器接缝供 S2/S3 | 上三者 | S1 |
| `zip.{hpp,cpp}` | ZIP 目录解析 + raw deflate（zlib inflate，`windowBits=-15`） | zlib | S2 |
| `xml.{hpp,cpp}` | 够用级 XML 解析（跳过注释/PI、实体、属性），不引第三方 | 无 | S2 |
| `features.{hpp,cpp}` | 由 XML 构节点树：类型、地址链（指针→struct 偏移）、枚举、量程、Converter | `xml` | S2 |
| `nodes.{hpp,cpp}` | `NodeAccess`：按名字类型感知读写 + 写后读回重试 | `features`+`register_io` | S2 |
| `manifest.{hpp,cpp}` | 0x60000 表（count/entry@+8/address@+0x10/size@+0x18/hash@+0x20）→ 取 ZIP → 校验 | `zip` | S2 |
| `native_mvs_api.{hpp,cpp}` | `NativeMvsApi`：把 U3V 能力适配成 `MvsApi`；控制类操作实现，取流恒 `kNotSupported` | 上各层 | S3 |
| `usb3_permissions.{hpp,cpp}` | 纯函数：设备节点权限判定 + 修复提示文案（udev 规则路径/命令） | 无 | S0 |

构建归属（`CMakeLists.txt`，由 lead 统一维护）：

- `diesel_hikvision_core_objects`：protocol/abrm/manifest/zip/xml/features/nodes +
  `usb3_permissions`（**不含 libusb**，可离线单测、可在 CI 无 libusb 时编译）。
- `diesel_hikvision_backend_objects`：transport/control/native_mvs_api（**仅当
  `DIESEL_HIKVISION_NATIVE_USB3=ON`**）。
- 依赖新增：`zlib`（core）、`libusb-1.0`（backend，`pkg-config` 探测）。
  `DIESEL_HIKVISION_NATIVE_USB3` 默认 `AUTO`：找到 libusb 即 ON，否则 OFF 并打印提示。
  理由记入 `decision.md`：USB3 Vision 必须直接访问 U3V 协议，无 libusb 无法实现，
  且它比 MVS SDK 小两个量级、可静态/动态链接、无需 root 安装。

## 5. 阶段验收（对应 issue 验收项，2026-12-12 全部通过）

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
   streaming、不崩溃、不假装成功。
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
S3 写 `native_mvs_api` 与 `camera_public_factory.cpp`；`CMakeLists.txt` 只由 lead 改。

## 7. 风险与欠账

- **单次大读（≥4096 B）设备不回应**：真机复核表明旧结论「READ ≥2048 B 必 wedge、
  需物理拔插」是主机接收缓冲只有 2048 B、小于 ACK 帧（12+payload）导致的尾部字节
  滞留端点失步，不是设备硬限制；现收帧改为「先收 12 B 头、再按头里声明的长度收满」，
  2048/2060 B 单次读通过，≥4096 B 设备不回应但链路自行恢复。生产路径仍按 1500 B
  分片（`kSingleReadLimit`）是**时延策略**（单事务更可控），不是设备上限。
- 真机 HIL 结论依赖当下插着的相机（MV-CS016-10UC `DB2967158`，Bus 004 Dev 007）；
  **CI 永远没有相机**，所以协议/语义层由离线单测覆盖，HIL 结论单独记账（§8）。
  换一台主机或另一台相机的复跑未做。
- SBRM 布局与 U3V 1.0 不符（以实测为准）；事件通道 `0x82`、心跳/会话、拔插恢复、
  多相机、DMA 大缓冲均未实现或未验证（S5）。
- 时间戳语义、GigE 路径回归、Windows 构建未覆盖。
- 已知技术债（审计共 21 条 P2，下列 8 条与 USB3 直接相关）：`FloatReg` 缺 `register_type` 门；
  `plan_usb3_open` 返回码与头注释不符；未知节点占位文案自相矛盾；
  `mvs_nodes.cpp` 的可选节点写入失败仍写 stderr（该文件不在本 PR 变更内，属既存欠账；
  USB3 路径的 stderr 输出已删除）；PENDING 超时未按 payload 缩放；wedge 诊断只统计接收
  超时（写失败/设备错误不计入）；ZIP data descriptor / EOCD 无 fixture；
  `apply_config` 无回滚。

## 8. 验收记录（2026-12-12）

环境：Ubuntu 22.04（内核 6.8.0）、GCC 11.4、CMake 3.22.1、libusb 1.0.25、zlib 1.2.11；相机
MV-CS016-10UC（`2bdf:0001`，S/N `DB2967158`，Bus 004 Dev 007，固件
`V4.5.3 251219 1723896`）。

构建与单测（默认 `DIESEL_HIKVISION_NATIVE_USB3=AUTO→ON`）：`ctest` 全绿（`AUTO→ON`
与显式 `=OFF` 两种构建；分组计数见 PR #33 正文）；clang-format `--dry-run --Werror`
全绿；colcon 4 包构建 rc=0；`ldd` 无 MVS 库，core 测试源码无 MVS 头。复跑命令：
`cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure`
（native OFF 追加 `-DDIESEL_HIKVISION_NATIVE_USB3=OFF`）。

### Issue #22（USB3 Vision 控制通道脱离 MVS）

| 阶段 | 验收要点 | 结论 | 证据 |
|---|---|---|---|
| S0 | udev 规则、安装路径、可执行权限提示 | PASS | `usb3_permissions` 用例全绿；安装树逐字节一致 |
| S1 | 枚举 / 组帧 / ACK / ABRM / 分片 / 大读恢复 | PASS | HIL 检查点全过；1000 READ 0 失败；2048/2060 B 单次读通过 |
| S2 | manifest / ZIP / XML / 节点语义与换算 | PASS | 哈希与基线一致；1685 节点；七节点 20 轮 ≤7 ms |
| S3 | `NativeMvsApi` + 后端分派 + `camera_up --transport usb3` | PASS | `--probe` EXIT=0；`start()` kNotSupported 且状态不变 |
| S4 | GVSP 取流 | 未做（挂起） | `start_grabbing()` / `get_frame()` 恒 `kNotSupported` |
| S5 | 拔插恢复 / 事件 / 心跳 / 多相机 / DMA | 未做（挂起） | 只记欠账，见 §7 |

取流未实现属 S4/S5：所有取流路径明确报错，不进入 streaming、不伪造数据；依赖 MVS 的
真机项（枚举 / open / 节点读写 / 权限诊断）已由原生控制通道 HIL 覆盖。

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

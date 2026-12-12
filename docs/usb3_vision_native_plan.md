# USB3 Vision 控制通道脱离 MVS SDK：优化与落地计划

> 承接 [issue #22](https://github.com/ZQU-Foray/diesel_platform/issues/22) 与
> [issue #19](https://github.com/ZQU-Foray/diesel_platform/issues/19)。
> 分支：`pref/usb3-vision-native`（从 `refactor/three-layer-architecture` 7cb7d27 切出）。
> 本轮计划在 `refactor/three-layer-architecture` 上开发，PR 目标分支为该分支；待三层
> 重构合入 `dev` 后再改指向 `dev`（AGENTS.md 要求 PR 目标 `dev`，此处是唯一例外，
> 因为 `dev` 仍是 `hal::` 旧结构，而 issue 通篇按 `adapted::` 描述）。

## 1. 目标

在**不安装、不链接 Hikvision MVS SDK** 的前提下，用 libusb 打通 MV-CS016-10UC 的
USB3 Vision 控制通道，并把它接入现有 `detail::MvsApi` 抽象；取流（GVSP）本轮不做，
`start()` 返回可读错误，绝不伪装成功。

## 2. 范围

| 阶段 | 内容 | 本轮 |
|---|---|---|
| S0 | udev 规则、安装路径、权限不足的可执行提示（#19） | 做 |
| S1 | U3V 控制核心：枚举/open/claim/release、U3VCP 组帧、READ/WRITE、ACK 校验、重试、ABRM | 做 |
| S2 | manifest ZIP + GenICam XML + 节点树 + 类型感知读写 + Gain/Exposure/FrameRate 语义 | 做 |
| S3 | 驱动集成：`NativeMvsApi` + 后端选择 + `camera_up --transport usb3` 打通控制通道 | 做 |
| S4 | GVSP 取流（含帧率、时间戳、丢包统计） | 不做，单开 PR |
| S5 | 拔插恢复、事件通道、心跳、多相机、DMA 大缓冲 | 不做，只记录欠账 |

## 3. 证据链（只读，禁止删改）

| 材料 | 路径 | 用途 |
|---|---|---|
| t1 独立探针（纯 libusb，28 检查点全过） | `.dsh-tmp/usb3-probe/` | 协议/接口/ABRM 事实来源，可移植 |
| t2 独立重写（44 检查点全过） | `.dsh-tmp/usb3-verify/` | 关键数值、XML/ZIP 逐字节校验、wedge 边界 |
| 实测基线 | manifest ZIP `73c9bee3…aa7e7c`（100,375 B）、GenICam XML `fbe0348b…2f6a`（1,119,900 B） | S2 验收哈希 |

移植原则：以 t1/t2 的**事实**为准，代码按本仓规范重写；t1 报告里的两处错误
（ACK status 在 offset 4 而非 6；SBRM hexdump 与 log 不符）不得沿用。

## 4. 分层与文件映射

新增内部目录 `src/hikvision/u3v/`（`src/` 私有头，不进 `include/`）：

| 文件 | 职责 | 依赖 | 归属 |
|---|---|---|---|
| `register_io.hpp` | `RegisterIo` 抽象：64 位地址读/写，控制通道唯一接缝 | 无 | 已冻结（本计划） |
| `protocol.{hpp,cpp}` | 12 B U3VCP 组帧/解帧、命令/状态码、ACK id 校验、分块、请求 id | 无 | S1 |
| `abrm.{hpp,cpp}` | ABRM 字段表（ModelName/Serial/manifest 地址/SBRM/HeartbeatTimeout…） | `register_io` | S1 |
| `transport.{hpp,cpp}` | libusb 枚举/claim/release、bulk 事务、重试与超时、wedge 防护、`LibusbRegisterIo` | libusb | S1 |
| `control.{hpp,cpp}` | `U3vControl` 门面：枚举 → open → ABRM → 读寄存器/节点 | 上三者 | S1 |
| `zip.{hpp,cpp}` | ZIP 目录解析 + raw deflate（zlib inflate，`windowBits=-15`） | zlib | S2 |
| `xml.{hpp,cpp}` | 够用级 XML 解析（跳过注释/PI、实体、属性），不引第三方 | 无 | S2 |
| `features.{hpp,cpp}` | 由 XML 构节点树：类型、地址链（指针→struct 偏移）、枚举、量程、Converter | `xml` | S2 |
| `nodes.{hpp,cpp}` | `NodeAccess`：按名字类型感知读写 + 写后读回重试 | `features`+`register_io` | S2 |
| `manifest.{hpp,cpp}` | 0x60000 表（count/entry@+8/address@+0x10/size@+0x18/hash@+0x20）→ 取 ZIP → 校验 | `zip` | S2 |
| `native_mvs_api.{hpp,cpp}` | `NativeMvsApi`：把 U3V 能力适配成 `MvsApi`；控制类操作实现，取流 `kUnsupported` | 上各层 | S3 |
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

## 5. 阶段验收（对应 issue 验收项）

S0：

1. 规则文件 `data/udev/99-diesel-usb3vision.rules`：`idVendor=2bdf`，`MODE="0660"`，
   `GROUP="plugdev"`，不夺走 MVS 规则已匹配设备的写权限。
2. `cmake --install` 安装到 `share/diesel/udev/`，文档给 `sudo install -m 644 … /etc/udev/rules.d/`
   与 `udevadm control --reload-rules && udevadm trigger` 两条离线步骤。
3. 无规则时 `camera_up --transport usb3` 报错含：设备节点路径、所需规则文件名与命令。
4. 文档同批提交：`docs/driver_deployment.md`、`docs/driver_hikvision.md`、`README.md`
   （「设备网络自举」→「设备自举」），`tree.md` 记新目录。

S1：

1. 识别 `2bdf:0001` + IAD interface class 5（USB3 Vision），打印 model/serial（ABRM）。
2. `GET_INFO`/ABRM 4 个关键字段；未知命令返回 `0x8003` 且不崩。
3. 1000 次 `READ 0x100000+` 0 失败（含 1024/1500 B）。
4. ACK id 错配 → 丢弃并重试，上层看到成功。
5. 反向端点（OUT 收到 CM D）被拒绝并报错。
6. `READ size >= 2048` 在**调用侧**拒绝（`kInvalidArgument`），不发给设备。
7. 离线单测：组帧 golden bytes（12 B 头、READ/WRITE payload）、status 分类、
   分块边界、ACK id 错配重试、超时重试次数上限。

S2：

1. 实机取 manifest → ZIP → 解出的 XML，SHA-256 与基线一致。
2. 7 个节点（GainRaw/ExposureTime/FrameRate/Width/Height/PixelFormat/TriggerMode）
   写后读回一致；测完恢复原值；非法地址读错误可读。
3. IntReg 绝不被 float 位型写入（类型检查单测）。
4. Gain dB ↔ GainRaw 双向换算单测（含钳位、舍入）。
5. 写后读回：250–400 ms 重试、20 轮一致。
6. 离线单测：ZIP（stored+deflate）、XML（注释/嵌套/枚举）、地址链、节点类型、
   量程、非法 XML 报错不崩。

S3：

1. 无 MVS 时：`camera_up --transport usb3 --serial DB2967158 --probe` 能 open、
   打印 info（model/serial/transport=usb3）。
2. `apply_config()` 通过（Gain/Exposure/FrameRate/宽高/像素格式/触发模式），
   失败时错误含节点名与期望值。
3. `start()` 返回 `kUnsupported`，文案含「GVSP 取流未实现（S4）」；状态机不进入
   streaming、不崩溃、不假装成功。
4. 现有 mock 单测全绿（core 测试不链 SDK、不 include MVS 头）。
5. 离线：用伪 `RegisterIo` + 仓库内小 XML fixture 驱动 `NativeMvsApi`，
   覆盖 open/apply_config/start 三条路径（无硬件可回归）。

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

- **READ ≥ 2048 B 会让设备 wedge**（reset/drain/clear_halt 都无效，必须拔插）：
  调用侧硬性拒绝，HIL 脚本只用 ≤1500 B。
- 真机 HIL 结论依赖当下插着的相机；本会话 `lsusb -d 2bdf:0001` 可见，但
  **CI 永远没有相机**，所以离线单测必须覆盖协议/语义层，HIL 结论单独记账。
- SBRM 布局与 U3V 1.0 不符；事件通道/心跳/拔插恢复未验证（S5）。
- 时间戳语义、GigE 路径回归、Windows 构建未覆盖。
- `apply_config()` 的成功依赖设备 XML 与节点语义一致；若某节点不可写，
  需降级为可选（记录 warning），不得让 open 失败——由 S3 实现时判定并留痕。

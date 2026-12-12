# Livox 驱动（diesel_platform_driver_livox）

> 依赖：`diesel_platform::adapted` · Livox SDK2 v1.3.1（可选）
> 目标机型：Mid-360 / Mid-360s（4 线）、HAP（6 线）

## 1. 包结构

```text
src/diesel_platform_driver_livox/
├── cmake/
│   ├── FindLivoxSDK2.cmake     暴露 LivoxSDK2::shared
│   └── diesel_platform_driver_livoxConfig.cmake.in
├── include/diesel/platform/driver/livox/lidar.hpp   公共工厂（无 SDK 类型）
├── src/livox/
│   ├── lidar.cpp               生命周期、配置、取流线程（核心对象）
│   ├── lidar_impl.hpp
│   ├── lidar_public_factory.cpp 公共 make_lidar（后端对象）
│   ├── livox_runtime.cpp/.hpp  进程级 SDK 单例、handle 路由、回调接收器
│   ├── livox_api.hpp           SDK 函数表抽象
│   ├── livox_api_real.cpp      真实 SDK（仅 DIESEL_BUILD_DRIVER_LIVOX=ON）
│   ├── livox_api_stub.cpp      stub（默认，open 返回 kSdkUnavailable）
│   ├── packet_parser.cpp/.hpp  36 字节头 + 点/IMU 解析
│   ├── frame_assembler.cpp/.hpp frame_cnt 组帧、逐点时间、帧池写入
│   └── config_json.cpp/.hpp    生成 Livox 网络配置 JSON
└── test/livox/
    ├── ..._test.cpp            协议 / 组帧 / mock 生命周期（core，不含 SDK）
    └── backend_test.cpp        后端能力（OFF 断言 kSdkUnavailable）
```

公共头只暴露 `make_lidar(const adapted::LidarConfig&)`，不出现任何 SDK 类型。

构建目标：

- `diesel_livox_core_objects`：协议、运行时、组帧、JSON，**不链接 SDK**；
- `diesel_livox_backend_objects`：`livox_api_real.cpp` 或 `livox_api_stub.cpp`；
- 最终库 = core + backend；mock 测试只链 core，因此任何开关下都不需要 SDK；
- `DIESEL_LIVOX_SDK_PROVIDER=SYSTEM|PREBUILT` 决定 `FindLivoxSDK2.cmake` 的搜索范围。

## 2. 线程模型

```text
SDK 回调线程
  └─ CallbackSink::push()：长度校验 → 打接收时间戳 → memcpy 到 SpscQueue
解析线程（每个雷达一个）
  └─ try_pop → 解析头 → IMU 入队 / 点云写入 FramePool → frame_cnt 变帧 → publish
消费线程（每个雷达一个）
  └─ read() 取最新帧租约；read_imu() 取 IMU 队列
控制线程
  └─ open/start/stop/close/recover；commands 不在回调里执行
```

- 回调路径不加锁、不分配、不打日志；队列满时计数并丢包；
- 原始包环默认 4096 槽 × 1500 B（约 6 MB/雷达）；
- 解析线程轮询间隔 200 µs，10 Hz 点云下额外延迟可忽略；
- `FramePool` 采用最新帧邮箱，消费者慢时丢旧帧并累计 `dropped`。

## 3. SDK 运行时与多雷达

Livox SDK2 的 `LivoxLidarSdkInit/Uninit` 是**进程级单例**，不能并发重复调用。

`LivoxRuntime`：

- 引用计数：第一个 `Lidar::open()` 初始化并 `LivoxLidarSdkStart()`，
  最后一个 `close()` 反初始化；
- 所有雷达共享一份 JSON 配置与全局回调；
- 回调按 `handle`（雷达 IP 的网络字节序）路由到 `CallbackSink`；
- 只配置 `serial` 时，`InfoChangeCallback` 按序列号/ IP 绑定 handle；
- `close()` 不立即销毁 sink，而是移入墓地；`LivoxLidarSdkUninit()` 返回后
  再统一释放，避免回调在飞行时访问已释放内存；
- 进程内只允许一个 `LivoxApi` 实现；混用真实/stub/mock 返回 `kNotSupported`。

### 3.1 控制应答生命周期

控制命令（`set_*` / `query_internal_info` / 复位 / 时间同步）的应答是**异步回调**，
而命令由调用方线程等待。等待方的对象可能先于回调消失，SDK 又无法取消已发出的命令，
因此应答的归属靠 **token 匹配**，而不是靠回调拿到谁的指针直达：

- `AwaitRegistry` 持有 `token -> shared_ptr<State>`，`State` 堆分配，**永远不会因为等待方返回而
  销毁**；等待方栈上的 `ControlWaiter` 只是一个句柄；
- 交给 SDK 的 `client_data` 指向进程级静态槽位 `&slots[token]`，内容是 `(generation << 32) | token`。
  回调只从中读一个整数，不解引用任何等待方对象；
- **容量是「同时在途」而非「累计」**：`create()` 分配最小的空闲槽号，256 个槽是硬上限，
  超过只会让那一条命令在**发命令之前**就报错（12 处入口都检查），不会让后续命令永久失效；
- **槽位复用由代次号作纵深防御**：每个槽每复用一次代次加一。当前实现中 `sweep()` 只在没有
  在途命令时回收、且只回收已有定论的条目，跨代迟到理论上不会产生；代次比对保证将来若放宽
  回收策略（例如按时间回收）也不会误投。迟到回调读出的代次与当前 `State` 不一致时只记迟到；
- `complete(token, generation, ...)` 幂等：同一条命令的第二次应答不覆盖第一次的结果，只记迟到；
- 回收：`sweep()` **只在没有任何在途命令时**回收，且只回收「完成序号比最新完成序号早 64 条
  以上」的条目；槽位将满时把保留窗口收缩到 8 条，保证命令不会因为诊断记录而注册失败。
  因此稳态下同时只能有约 `256 - 64` 条命令未完成（逐条等待的调用模式不会触及这个上限）；
  注意这里**没有任何顺序假设**：SDK 的 `CommandsHandle`
  （`sdk_core/command_handler/general_command_handler.cpp:786-809`）遍历按 seq 排序的 map，
  把所有各自到期的命令一次性收集再回调，`SendCommand` 也不在 `commands_mutex_` 之下
  （`:744-745` 调用 `SendCommand`、`:772-778` 才是 `AddCommand` 加锁），**迟到通知可能乱序**。
  安全来自「`State` 不因超时销毁 + 全部定论才回收」，代次比对是纵深防御，不是顺序假设。

详见 [decision.md](../decision.md) 2026-12-07「Livox 异步控制应答的 awaiter 生命周期（Issue #11）」。

## 4. 包解析

固定头 36 字节：

| 偏移 | 字段 | 说明 |
|---|---|---|
| 0 | version | 协议版本 |
| 1 | length | 头 + 载荷总长（小端 u16） |
| 3 | time_interval | 点间隔，单位 0.1 µs |
| 5 | dot_num | 包内点数 |
| 7 | udp_cnt | 帧内包序号，0 为首包 |
| 9 | frame_cnt | 帧号（u8，回绕） |
| 10 | data_type | 0x00 IMU / 0x01 高精度 / 0x02 低精度 / 0x03 球坐标 / 0x11 双回波 |
| 11 | time_type | 0 NoSync / 1 PTP / 2 GPS / 3、4 PPS |
| 28 | timestamp | 首点时间（ns） |

点转换：

- 高精度 `int32 mm` → m；低精度 `int16 cm` → m；
- 球坐标：`depth` mm、`theta/phi` 0.01°；`x = d·cosθ·cosφ`，`y = d·sinθ·cosφ`，`z = d·sinφ`；
- `line = i % line_num`，与 `livox_ros_driver2` 一致（按包内点序号）；
- 逐点时间：`(i × time_interval × 100) / dot_num` ns，先乘后除避免累计误差；
- 双回波 `0x11` 在 SDK v1.3.1 公共头中无结构定义，返回 `kUnsupportedFormat`。

## 5. 组帧

帧边界（任一条件）：

- `frame_cnt` 变化（重复扫描的有效帧号）；
- `udp_cnt == 0` 且当前帧非空（有意义的帧起始）；
- 距当前帧首包达到 `frame_duration_ms`（默认 100 ms）。

> **Mid-360 非重复扫描下 `frame_cnt` 无效**，`udp_cnt` 也可能不回零；
> 必须依赖时间窗口切帧，否则会一直累积、永远不发布。

其他约定：

- 首包的 `timestamp` 作为 `base_time` / `device_base_time_ns`；
- 点缓冲满时丢弃当前帧剩余包，`points_dropped` 累计；
- 无空闲帧槽时丢帧并 `dropped_frames++`，不阻塞解析线程；
- 超过 `frame_timeout_ms` 无新包时发布当前帧（防止最后一帧滞留）；
- `stop()/close()` 时 `flush()` 当前帧；
- 输出传感器安装系，外参不在此处应用。

## 6. 时间语义

| `time_type` | HAL `TimestampSync` | `base_time` / `stamp` |
|---|---|---|
| 0 | `kNoSync` | 置零，保留 `device_base_time_ns` |
| 1 | `kPtp` | 设备时间直接作为绝对时间 |
| 2 | `kGpsPps` | 同上 |
| 3、4 | `kPps` | 置零（PPS 不保证 Unix 纪元） |
| 其他 | `kUnknown` | 置零，不猜测 |

- `receive_stamp` 始终是 `SteadyClock` 接收时刻；
- IMU 单独带 `stamp` / `device_time_ns` / `sync`；
- **Livox IMU 原始加速度单位是 g**，驱动乘以标准重力 `9.80665`，
  输出 HAL 约定的 `m/s²`；陀螺保持 `rad/s`；
- 驱动**不会**用主机时间替换设备时间；需要绝对时间时由 PTP/GPS 或上层换算；
- 与 `livox_ros_driver2` 的 NoSync 行为不同，避免静默混用时间域。

## 7. 配置 JSON

`config_json_path` 为空时，驱动按 `host_ip` 生成**两个**设备段：

```json
{
  "MID360": { "lidar_net_info": { "...": 0 }, "host_net_info": [{ "...": "..." }] },
  "Mid360s": { "lidar_net_info": { "...": 0 }, "host_net_info": [{ "...": "..." }] }
}
```

- SDK v1.3.1 用 **`"MID360"`** 表示 Mid-360（dev_type 9），
  用大小写敏感的 **`"Mid360s"`** 表示 Mid-360s（dev_type 35）；
- 缺少对应段时，SDK 检测到设备后会在 `type_lidars_cfg_map_` 查不到类型而直接返回，
  **不会触发 InfoChange**；
- 默认使用**单播**（不写 `multicast_ip`）；需要组播时在自定义 JSON 中加入
  `multicast_ip`，并确保主机加入该组播组、网桥允许转发；
- 端口取 Livox-SDK2 v1.3.1 sample 默认值；
- 文件权限 `0600`，目录默认 `$XDG_RUNTIME_DIR/diesel_livox`；
- 生成前检查 `host_ip` 是本机网卡地址；自定义 JSON 时跳过该检查；
- 多雷达共用一个 host 配置，SDK 按 handle 区分数据来源。

## 8. 生命周期与恢复

```text
kClosed -> kOpening -> kOpen -> kStreaming -> kStopping -> kOpen -> kClosed
              |            |
              +-> kError <-+
                     |
                kRecovering -> kOpen ...
```

- `open()`：校验配置 → 初始化 SDK → 建立队列/帧池 → 注册 sink；
- `start()`：等待 `InfoChange`（最长 5 s）→ 下发工作模式/点类型/扫描模式
  （5 次重试，间隔 100 ms）→ 启动解析线程。每条命令都走**两段式**：先看同步返回码，
  再等雷达的异步应答（最长 1200 ms，`kControlTimeout`）；SDK 状态失败或雷达业务码非 0
  都算失败；重试时**只重发失败的那一条**。超时窗口的取值有约束：SDK 给每条命令挂的超时是
  1000 ms（`KDefaultTimeOut`，扫描粒度 50 ms），到期必定回调一次 `kLivoxLidarStatusTimeout`。
  本仓窗口因此取 `1000 + 50 + 150 = 1200 ms`——**必须严格大于 SDK 窗口**，SDK 的这次通知才会
  落在等待期内、被正确的 token 收下，翻译成 `kSdkError`（`vendor_code = -4`）。
  若本仓先放弃（例如窗口被调小），该通知就成为**迟到应答**：它仍按 token 找到原命令，
  只累加迟到计数，既不会崩溃，也不会被下一次重试（新 token）认领；
- `stop()`：置 sink 非活跃、停止并 join 解析线程、flush 当前帧；
- `close()`：幂等；释放队列/帧池，注销 sink，最后一个实例触发 SDK Uninit；
- `recover()`：stop → 释放 → 按 100/200/400/800/1600 ms 退避重新 open/start；
  成功后 `reconnects++`；
- 掉线期间已发出的 `FrameLease` 仍有效（帧池由 `shared_ptr` 保活）。

## 9. 错误映射

| 场景 | `ErrorCode` |
|---|---|
| 缺少 serial/ip、非法参数、host_ip 不合法 | `kInvalidArgument` |
| 未启用 SDK（stub） | `kSdkUnavailable` |
| SDK init/命令失败 | `kSdkError`（`vendor_code` 保存 `livox_status`，雷达拒绝时保存业务码） |
| 命令已发出但雷达无应答 | `kTimeout`（1200 ms，`kControlTimeout`） |
| SDK 超时通知（`kLivoxLidarStatusTimeout` = -4） | `kSdkError`，`vendor_code = -4` |
| 等待设备上线超时 | `kTimeout` |
| 读取无数据 | `kTimeout` / `kNoData` |
| 未 open/start | `kNotOpen` |
| 双回波、未知点类型 | `kUnsupportedFormat` |

## 10. 测试

两个测试可执行文件，合计 59 个用例（ctest 按用例注册，也是 59）：

- `diesel_platform_driver_livox_tests`（58 个，只链 core + mock，不需要 SDK/硬件）：
  - `packet_parser_test`（11）：头字段、高/低/球坐标转换、逐点时间、line、IMU、
    time_type 映射、handle 字节序、越界与双回波；
  - `config_json_test`（5）：端口、host_ip、文件权限、默认路径、`MID360` + `Mid360s`；
  - `frame_assembler_test`（6）：变帧发布、时间窗口切帧、空闲超时、NoSync 时间置零、
    溢出、槽位耗尽；
  - `lidar_test`（12）：完整生命周期、点云/IMU（含 g→m/s²）、统计、超时、
    多 handle 路由、SDK handle 与 IP 预绑定不一致时的回退、恢复、资源构造失败降级；
  - `livox_control_test`（6 · `livox_api_test.cpp`）：stub 后端与其配置校验；
  - `async_control_test`（5）：同步码/业务码成功与失败、负状态码（-4）保真、无应答超时；
  - `control_await_test`（13）：Issue #11 回归。T1 超时前应答成功且不泄漏；T2 超时后迟到应答
    只记迟到；**T3 上一条命令的迟到应答不改写下一条（新 token）的结果**；T4 SDK 超时通知
    打到正确 token → `kSdkError(-4)`；T5 `abandon()`/`uninit()` 让等待方立即失败、迟到回调安全；
    T6 query 应答体为空时拒绝；T7 三条用**等比缩小 25 倍**的假 SDK 线程跑全链路
    （窗口 48 ms / SDK 40 ms / 轮询 2 ms / 重试 4 ms），分别验证「第一条迟到不影响第二条」、
    「两条都不应答时报 `kSdkError(-4)`」、「本仓先超时则迟到通告不改结果」；
    T8 两条验证**连续 300 条命令全部登记成功**且槽位复用时代次单调递增；
    另有未知 token 只记迟到、`sweep()` 不回收在途条目两条契约用例。
- `diesel_platform_driver_livox_backend_tests`（1 个）：
  - OFF 断言公共工厂 `open()` 返回 `kSdkUnavailable`；
  - ON 只验证真实后端能构造，不打开设备。

验证记录（2026-12-07，Issue #11 修复 + 返工后实测）：

- 常规构建（OFF）：`ctest` 59/59 通过；`-R "Livox|Backend|Control"` 25/25 通过；0 条 warning；
- 常规构建（ON，`-DLIVOX_SDK2_ROOT=/home/ryanz/.local`）：59/59 通过，
  `-Wall -Wextra -Wpedantic` 下 0 条 warning（`livox_api_real.cpp`、`livox_control_await.cpp`
  均确认被重新编译）；
- ASan + UBSan（OFF，独立 build 目录，`-fno-sanitize-recover=undefined`）：
  `-R "Livox|Backend|Control"` 25/25 通过，0 条 sanitizer 报告；T3/T7/T8 连跑 3 轮亦 0 报告；
  唯一例外是 `LidarTest.OpenReportsResourceConstructionFailureInsteadOfThrowing`：它故意把
  `RLIMIT_AS` 压到 64 MiB 来触发分配失败，与 ASan 自己的 shadow memory 布局冲突，直接报
  `ERROR: Failed to mmap` 中止进程。这是**ASan 与「故意压榨地址空间」类用例的已知冲突**，
  与本次改动无关——同一条用例在常规 OFF 构建下通过。ON + ASan 组合未执行（预编译 SDK `.so`
  在 LeakSanitizer 下报 leak 属预期），因此不作声明；
- 独立对抗复核：复核方的 `adv_timing` 定时 harness 中驱动 800/1200 ms 窗口的各段全部通过；
  该 harness 的 E 段断言的是旧缺陷（「400 条内必定耗尽」），修复后按预期变红；「连续命令
  永不耗尽」由 `T8_ThreeHundredSequentialCommandsAllRegister` 单独覆盖；
- `ldd`：core 测试不出现 Livox SDK；backend 测试在 ON 下链接 SDK；
- 安装后下游 `find_package(diesel_platform_driver_livox)` 可链接
  `diesel_platform::driver_livox`；只有 ON 静态库才经 `find_dependency(LivoxSDK2)`
  重新定位，OFF 构建在无 SDK 的机器上可直接配置成功。

## 11. 已知限制

- 实机已验证：Livox Mid-360s（dev_type 35，SN `ARMCP7D0030195`），
  `192.168.1.195`，100 Mb/s；3 帧点云、IMU、PCD/PPM 输出均正常；
- 双回波 `0x11` 未实现，需要确认固件/SDK 版本与结构；
- `host_ip` 变化需要重新创建运行时（进程内只初始化一次）；
- 未做数据包 CRC 校验（SDK 已校验）；
- 多雷达共用一份 host JSON；如需不同主机 IP/端口，需扩展运行时配置；
- Mid-360s 的 SDK JSON 键是大小写敏感的 `"Mid360s"`，自定义 JSON 必须包含；
- 默认单播；组播需要自定义 JSON 中的 `multicast_ip` 并确保网桥转发。

## 12. 手动测试与点云查看

### 12.1 点云导出工具

构建时打开（需要 SDK ON）：

```bash
cmake -S src/diesel_platform_driver_livox -B ~/.cache/diesel-platform-build/livox-on \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$HOME/.cache/diesel-platform-prefix" \
  -DDIESEL_BUILD_DRIVER_LIVOX=ON \
  -DDIESEL_LIVOX_SDK_PROVIDER=PREBUILT \
  -DLIVOX_SDK2_ROOT="$HOME/.cache/diesel-platform-prefix/livox-sdk2" \
  -DDIESEL_LIVOX_BUILD_TOOLS=ON
cmake --build ~/.cache/diesel-platform-build/livox-on -j"$(nproc)"
```

运行：

```bash
export LD_LIBRARY_PATH="$HOME/.cache/diesel-platform-prefix/livox-sdk2/lib:$LD_LIBRARY_PATH"

~/.cache/diesel-platform-build/livox-on/diesel_livox_dump \
  --host-ip 192.168.1.51 \
  --lidar-ip 192.168.1.195 \
  --frames 3 \
  --out /tmp/livox_cloud
```

输出：

- `/tmp/livox_cloud.pcd`：`x y z intensity time line`，可用 CloudCompare、
  MeshLab 或 Open3D 打开；
- `/tmp/livox_cloud.ppm`：俯视 XY 投影（按高度着色），直接查看：

```bash
imv /tmp/livox_cloud.ppm
# 或 xdg-open /tmp/livox_cloud.ppm
```

自检（不需要雷达，验证输出格式）：

```bash
~/.cache/diesel-platform-build/livox-on/diesel_livox_dump \
  --self-test --out /tmp/livox_selftest
imv /tmp/livox_selftest.ppm
```

流式输出（不落文件，直接给管道消费）：

```bash
~/.cache/diesel-platform-build/livox-on/diesel_livox_dump \
  --host-ip 192.168.1.51 \
  --lidar-ip 192.168.1.195 \
  --stream --frames 0 \
  | head -4
```

- stdout 每点一行 `frame x y z intensity time_s line`，首行为 `#` 表头；
  每帧 `fflush`，输出随传感器节奏实时可见；
- stderr 每帧一行 `[frame N] seq=... points=... interval_ms=... fps=...`，
  结束时打印汇总（帧数、点数、字节数、平均帧率、吞吐、丢包统计）；
- `--stream --frames 0` 表示持续输出，`Ctrl-C` / `SIGTERM` 收尾后退出；
- 流式模式**不写** PCD/PPM，点云不再累积在内存；
- SDK 的 console 日志默认写 stdout，会和点云混在一起：流式模式下程序先把真实
  stdout 保存到内部 fd，再把 fd 1 重定向到 `/dev/null`，因此管道里只有干净的数据流
  （实机验证 3 帧输出中 SDK 日志行数为 0）；需要看 SDK 日志请用非流式模式或 stderr；
- 下游提前关闭管道（如 `| head -4`）按正常结束处理（退出码 `0`）；
  其他写失败（如磁盘满）退出码 `7`。

无雷达时验证流式格式：

```bash
~/.cache/diesel-platform-build/livox-on/diesel_livox_dump --self-test --stream | head -4
```

### 12.2 官方工具（建议先做）

- **Livox Viewer 2**：官方 GUI，直接看实时点云、设备 IP、工作模式；
  如果它也发现不了设备，问题在硬件/网络，不在驱动；
- **livox_ros_driver2 + RViz**：已有 ROS 2 时运行
  `ros2 launch livox_ros_driver2 msg_MID360_launch.py`，在 RViz 添加
  `PointCloud2`；
- **Livox SDK sample**：`livox_lidar_quick_start <config.json>` 打印包统计，
  用于独立验证数据流。

### 12.3 发现/取流失败排查

`start()` 返回 `kTimeout` 时按顺序检查：

1. `ip -brief link show <iface>`：carrier 为 1，速率 100 Mb/s；
2. `ping <lidar-ip>`、`ip neigh`：确认 IP 与 MAC；
3. `ip addr`：确认 `host_ip` 确实在本机；
4. 用 tcpdump 看 56000 广播应答：
   - 若应答的 `dev_type=35`，JSON 必须包含 **`"Mid360s"`**（大小写敏感）；
   - 若应答的 `dev_type=9`，JSON 包含 `"MID360"`；
   - 两者都写入即可兼容；
5. 若日志出现 `Handle detection data` 但驱动仍 `kTimeout`：
   - SDK 的 handle 是 `s_addr`，与 `inet_pton` 结果一致；
   - 驱动会按 IP/serial 回退匹配，并覆盖为 SDK 的 handle；
6. 若 `packets_received > 0` 但 `frames_received == 0`：
   - Mid-360 非重复扫描的 `frame_cnt` 无效；
   - 检查 `frame_duration_ms` 是否大于 0（默认 100 ms）；
7. 组播配置下检查 `ip maddr`/`/proc/net/igmp` 与网桥
   `multicast_snooping`；默认单播不需要这些；
8. 直连网卡（不经网桥）排除中间设备。

### 12.4 实测记录（2026-10-19）

- 设备：**Livox Mid-360s**，`dev_type=35`，SN `ARMCP7D0030195`，
  IP `192.168.1.195`；
- 主机：`br-lidar` `192.168.1.51/24`，100 Mb/s；
- 配置：生成 JSON 同时包含 `MID360` + `Mid360s`，默认单播，
  `frame_duration_ms=100`；
- 结果：2 帧 × 20064 点，`packets_dropped=0`；
  `diesel_livox_dump` 输出 PCD/PPM，俯视图可见场景轮廓；
- IMU：`acc_z≈9.05 m/s²`（设备有倾斜），`gyro` 正常；
- 关键修复：Mid-360s 配置键、`s_addr` handle、时间窗口切帧、g→m/s²。

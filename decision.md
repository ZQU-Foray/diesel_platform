# 关键工程决策日志

> 记录 fork patch、换版本、**破坏性接口变更**、架构取舍。
> 格式见 `foray_docs/repository_structure.md` §7.2。

---

## Decision

Date: 2026-02-19

Context: 本仓从 0 初始化。需要确定它在整体架构中的位置与依赖边界。

Decision: 本仓定位为 **L1** 层，owner 角色为「平台」，
依赖层级 X2。

Reason:
- 切分判据 C1–C6 见 `foray_docs/repository_structure.md` §1
- 粒度结论：**一个仓 = 一个团队角色 + 一个变更率档位**
- 零业务语义，被所有层依赖，**最稳定**

Alternatives:
- 并入相邻仓（减少仓库数量，但违反团队边界或变更率差异）

Rejected:
- 按 ROS 2 package 粒度切仓 —— 会导致版本矩阵地狱
- 按分层机械切仓 —— 会切断团队边界（Conway）

---

## Decision

Date: 2026-10-18

Context: L1 必须能脱离 ROS 单测，且本机开发环境（Arch）没有 ROS 2 Humble。
需要确定 L1 代码与 ROS 的耦合边界。

Decision: 新增 `diesel_platform_core`，采用**纯 CMake + C++17**，
不链接 `rclcpp`/`ament_cmake`；`package.xml` 声明 `build_type=cmake`，
使 colcon 与普通 `cmake` 都能构建。ROS 适配层后续单独成包。

Reason:
- L1 的验收要求包含「模块独立可测」；核心库不引入 ROS 才能在任意环境跑单测；
- 符合 README 纪律「不直接到处使用 ROS 2」与依赖倒置；
- `yaml-cpp` 与 GTest 均为 rosdep 已收录的键（`yaml-cpp` / `gtest`），
  ROS 2 工作空间与纯 CMake 环境都能安装。

Alternatives:
- 核心库使用 `ament_cmake`：`colcon test` 集成更顺，但本地无 ROS 时无法构建；
- 单个 `ament_cmake` 包同时容纳核心与 ROS 适配：简单，但会把 ROS 依赖
  传染给所有下游。

Rejected:
- 在核心公共头文件中暴露 `rclcpp` 类型；
- 为本地开发另建一套非 CMake 构建脚本（双重构建源）。

---

## Decision

Date: 2026-10-18

Context: `use_sim_time=true` 时 `/clock` 可能停流或跳变，安全相关超时不能
假设时间单调；急停硬路径要求不依赖中间件。

Decision: 时间抽象划分三个时钟域：`kSystemWall` / `kSteady` / `kSimulated`。
- `use_sim_time=false`：节点时间用 `SystemClock`，本地间隔用 `SteadyClock`；
- `use_sim_time=true`：节点时间用由 `/clock` 驱动的 `ManualClock`；
- **急停硬路径与本地看门狗一律使用 `SteadyClock`**；
- 仿真时钟在首帧 `/clock` 之前 `is_ready()==false`，`now()` 为零，
  调用方不得把零时刻用于超时判定；
- 时钟域在启动期选定，运行期不切换。

Reason:
- 仿真器暂停时仿真时间停止，基于它的急停定时器永远不会触发；
- NTP 校时会让墙钟回退，不能用于超时；
- 显式域标签（文档约定，类型上不携带）避免零开销抽象被破坏。

Alternatives:
- 只暴露一个 `now()`：接口简单，但无法表达就绪、单调与域约束；
- 在 `Timestamp` 内携带域标签：运行时开销与 ABI 复杂度上升。

Rejected:
- 用系统墙钟实现急停看门狗；
- 在仿真时间停流时仍按「最后已知时间」推进超时。

---

## Decision

Date: 2026-10-18

Context: 参数系统需要类型化校验与热加载，同时不能让运行期读取阻塞实时线程。

Decision: 采用「**不可变快照 + 原子替换**」：
- `ParamSchema` 声明类型、默认值、边界、枚举与 `hot_reloadable`；
- `ParamStore` 写入串行化，读取通过 `shared_ptr<const ParamSnapshot>` 无锁完成；
- 一次 `apply()` 要么整批生效，要么完全回滚；
- YAML 来源严格校验未知键，类型按 schema 解析；只允许 `int -> double` 宽化；
- `hot_reloadable=false` 的参数只能在启动期初始加载时写入；
- 多来源按顺序覆盖，对应 `shared.yaml` + `<robot>.yaml` 两级配置。

Reason:
- 实时线程只读快照，不持有写锁，也不会看到半新半旧的值；
- 严格未知键能把配置拼写错误在启动期暴露，而不是静默使用默认值；
- `int -> double` 宽化符合 YAML 使用习惯，反向窄化会静默截断。

Alternatives:
- 互斥锁保护一张可变映射：实现简单，但每次读取都加锁；
- 直接使用 ROS 2 参数服务：核心库将依赖 ROS，且类型校验能力有限。

Rejected:
- 忽略 YAML 中未声明的键；
- `double -> int` 隐式截断；
- 在实时线程中执行参数写入或 YAML 解析。

---

## Decision

Date: 2026-10-18

Context: 本单元只交付 L1 抽象，尚未引入 ROS。需要明确 `use_sim_time`
的落地位置，避免后续实现时语义漂移。

Decision: `use_sim_time` 的读取与 `/clock` 订阅放到后续的 ROS 适配包；
适配层构造并注入 `Clock&`，业务模块不直接持有 `rclcpp::Clock`。
本单元在 `docs/time_and_clock.md` 中冻结映射与就绪语义。

Reason:
- 保持核心库零 ROS 依赖；
- 注入 `Clock&` 使模块可在单测中使用 `ManualClock` 复现时序；
- 适配层可独立替换（ROS 2 / 回放 / 仿真器直连）。

Alternatives:
- 在核心库中预留 `rclcpp` 前向声明：仍会污染公共头文件；
- 各节点自行读取 `use_sim_time`：语义会再次分散。

Rejected:
- 在核心库中包含 ROS 头文件。

---

## Decision

Date: 2026-10-18

Context: 原计划把 L1 core 与 L2 HAL 拆成两个包（`diesel_platform_core`
与 `diesel_platform_hal`）。两者同仓、同 owner、同变更率，额外包会带来
重复的 package.xml、CMake 导出与 CI 条目。

Decision: 合并为一个包 **`diesel_platform`**，包内保留两个 CMake target：
`diesel_platform_core`（L1）与 `diesel_platform_hal`（L2）；
别名仍为 `diesel_platform::core` / `diesel_platform::hal`。

Reason:
- 符合「一个仓 = 一个团队角色 + 一个变更率档位」；
- 减少重复的构建/导出/CI 配置；
- L1/L2 边界由 target 与 `include/diesel/platform/{core 模块,hal}` 路径保留。

Alternatives:
- 保持两个独立包：边界更硬，但当前收益不足以抵消重复配置；
- 合并为单库：更简单，但会让只依赖 L1 的下游被迫链接 HAL。

Rejected:
- 继续按 ROS package 粒度细分。

---

## Decision

Date: 2026-10-18

Context: 整个软件系统需要统一的配置文件解析栈。需要确认归属，避免各仓重复实现。

Decision: **不新建仓**。解析机制归 `diesel_platform` 的 core target
（在现有 `param` 上扩展 `config`：分层、include、env 替换、来源追踪、CLI）；
机器人相关配置值与装配归 `diesel_robots`。

Reason:
- `foray_docs/repository_structure.md` §2 已把「参数系统」划给 `diesel_platform`；
- 同文档 §1 明确把「把 config 拆出独立仓」列为反模式，config 属于装配根；
- `diesel_robots` 已有远端仓，但目前只有骨架，尚无代码/配置；
- 平台组作为 owner，配置栈被所有仓依赖、变更率低，符合 C1/C2/C3。

Alternatives:
- 新建 `diesel_config`：仅在未来出现非 C++ 消费者、独立发布节奏或仓外工具链时再评估；
- 放到 `diesel_interfaces`：该仓是通信契约仓，不适合运行时配置解析。

Rejected:
- 各仓自行解析 YAML；
- 在装配根里实现通用解析库。

---

## Decision

Date: 2026-10-18

Context: HAL 与驱动需要统一的错误语义，现有 `ParamResult` 只服务参数系统。

Decision: 在 core 增加通用 `ErrorCode` / `Error` / `Result<T>` / `Result<void>`，
公共 API 不抛异常；驱动把 MVS/Livox 原始返回码放入 `Error::vendor_code`。
`ParamResult` 暂不迁移，后续再统一。

Reason:
- HAL/驱动/未来算法层都需要同一套错误语义；
- 保持现有参数 API 兼容，避免一次性大改。

Rejected:
- 每个模块自定义错误类型；
- 在公共 API 中使用异常。

---

## Decision

Date: 2026-10-18

Context: HAL 需要在不依赖 ROS/OpenCV 的前提下，为图像/点云提供稳定的读取接口，
并明确零拷贝边界与并发模型。

Decision:
- 采用 `FramePool<T>` + `FrameLease<T>`：
  - 固定槽位、预分配载荷、单写单读；
  - 最新帧邮箱，消费者慢时丢旧帧并计数；
  - `FrameLease` move-only；deleter 持有帧池 `shared_ptr`，租约可晚于设备销毁；
- **HAL 边界零拷贝**：SDK 取流/回调处允许一次入队拷贝，交给消费者后不再拷贝；
- 海康 `Get/Free` 固定在取流线程，规避官方未承诺的跨线程释放；
- 严格 SDK 缓冲直通模式作为后续可选项，不作为首期默认。

Reason:
- 一次 memcpy 相对于链路带宽与算法耗时占比很小；
- 固定槽位 + 无锁读写满足进程内软实时要求；
- 租约生命周期清晰，避免裸指针被下一帧覆盖。

Alternatives:
- 返回裸指针：需要调用方自己管理生命周期，易悬空；
- 每帧分配/返回 vector：热路径分配，不可接受；
- 严格零拷贝直通：需要跨线程 Free 或自建 UDP 收包，首期收益不足。

Rejected:
- 在 HAL 公共头中暴露 SDK 缓冲类型；
- 消费者直接调用 `MV_CC_FreeImageBuffer`。

---

## Decision

Date: 2026-10-18

Context: Livox SDK2 的 `LivoxLidarSdkInit/Uninit` 是进程级单例，
多雷达共享全局回调；回调线程不允许加锁/分配，且关闭一个雷达时可能有回调在飞行。

Decision:
- 增加 `LivoxRuntime`：引用计数管理 Init/Uninit，按 handle 路由全局回调；
- 每个雷达一个 `CallbackSink` + `SpscQueue<PacketSlot>`；
- `close()` 只把 sink 从路由表移除并移入墓地，等 `LivoxLidarSdkUninit()`
  返回后统一销毁；
- 回调只做长度校验、接收时间戳与一次 memcpy，解析/组帧在独立线程。

Reason:
- 避免在 SDK 回调中分配与长时间临界区；数据面回调（点云/IMU/心跳）不加锁（2026-12-07 修订，
  原文为「回调不允许加锁/分配」，控制面回调按 Issue #11 决策允许极短加锁，见下方条目）；
- 墓地机制保证回调线程不会访问已释放内存；
- 多雷达共享一份 SDK 初始化，符合 SDK 的进程级约束。

Alternatives:
- 每个雷达独立初始化 SDK：SDK 不支持；
- 回调中直接解析：会增加回调延迟并可能阻塞收包。

Rejected:
- 在回调中调用控制接口或重连；
- `close()` 后立即销毁 sink。

---

## Decision

Date: 2026-10-18

Context: Livox 包不携带 line 字段，`time_type` 语义与绝对时间可用性不一致，
双回波 0x11 在 SDK v1.3.1 公共头中无结构定义。

Decision:
- `line = i % line_num`，按包内点序号计算，与 `livox_ros_driver2` 一致；
- `time_type` 0 → NoSync、1 → PTP、2 → GPS PPS、3/4 → PPS、其他 → Unknown；
- 只有 PTP / GPS PPS 才把设备时间写入 `base_time` / `stamp`；
  NoSync / PPS / Unknown 一律置零；
- 双回波 0x11 返回 `kUnsupportedFormat`，不猜测布局。

Reason:
- 不伪造绝对时间，避免与其它传感器静默混用时间域；
- 与社区驱动保持字段语义一致，便于 point_lio/FAST-LIO 兼容；
- 未定义结构不能靠猜测解析。

Alternatives:
- PPS 时用主机时间补齐：会引入未标定的偏差；
- 自行猜测双回波布局：跨固件版本风险高。

Rejected:
- 在 HAL 内做跨传感器时间对齐；
- NoSync 时用 `SystemClock` 替换设备时间。

---

## Decision

Date: 2026-10-18

Context: 本机开发/CI 环境不一定安装 Livox SDK2，驱动仍需要可构建、可测试。

Decision:
- `DIESEL_BUILD_DRIVER_LIVOX` 默认 OFF；
- OFF 时构建 stub，所有控制接口返回 `kSdkUnavailable`，下游仍可链接；
- ON 时用 `LIVOX_SDK2_ROOT`/系统路径 `find_path` + `find_library`，
  找不到直接 `FATAL_ERROR`，不静默降级；
- 单元测试通过注入 `LivoxApi` mock 运行，完全不依赖 SDK/硬件。

Reason:
- 保持 CI 与无 SDK 开发环境绿灯；
- SDK 缺失在配置期显式失败，避免运行时才暴露；
- mock 覆盖协议解析、组帧、路由与恢复逻辑。

Rejected:
- 把 SDK 二进制提交到仓库；
- OFF 时仍假装初始化成功。

---

## Decision

Date: 2026-10-19

Context: 需要明确 Livox SDK2 的组织内依赖方式，并解决两个构建问题：
ON 时 mock 测试被迫链接真实 SDK；静态驱动库把构建机 SDK 绝对路径导出给下游。

Decision:
- **不 fork、不使用 submodule、不使用 FetchContent**；Livox-SDK2 v1.3.1
  以 commit `f5d9375f84efe2b15bc0a052d3e18482ed13adf4` 在
  `diesel_ws/.repos` 中 pin 到 `third_party/livox_sdk2`；
- 开发机默认安装到 `~/.cache/diesel-platform-prefix/livox-sdk2`；
  实机镜像固定 `/opt/diesel/livox-sdk2`；
- CMake 新增 `FindLivoxSDK2.cmake`，只暴露 `LivoxSDK2::shared`；
  `DIESEL_LIVOX_SDK_PROVIDER=SYSTEM|PREBUILT`，PREBUILT 要求 SDK 位于
  `LIVOX_SDK2_ROOT` 之下；
- 驱动拆成 `diesel_livox_core_objects`（无 SDK）与
  `diesel_livox_backend_objects`（real/stub）；mock 测试只链 core；
- `DIESEL_DRIVER_LIVOX_HAS_SDK` 作为最终 target 的 PUBLIC 定义（0/1），
  描述已安装产物能力；下游用 `#if` 判断；
- 静态库的 SDK 依赖以 `$<LINK_ONLY:LivoxSDK2::shared>` 导出，
  下游由包 Config 的 `find_dependency(LivoxSDK2)` 重新定位。

Reason:
- 符合组织规范：不提交厂商 SDK、不使用 submodule、不做无必要的 fork；
- 开发/CI 默认零 SDK 依赖，真实构建又能在任意部署前缀复现；
- imported target 消除绝对路径泄漏，`HAS_SDK` 让下游在编译期识别能力。

Alternatives:
- fork `Livox-SDK2-foray-fork`：仅在未来必须打 patch 时启用；
- 单一目标 + 源码宏切换：仍会让 mock 测试链接 SDK；
- 共享库驱动：可避免 LINK_ONLY，但会改变现有静态库部署形态。

Rejected:
- 在 `src/` 下放第三方 SDK 源码；
- 让 ON 构建的 mock 测试依赖 SDK 运行库；
- 在安装导出中写死构建机 SDK 路径。

---

## Decision

Date: 2026-10-19

Context: 实机 HIL 发现三类问题：SDK 只识别 Mid-360s（dev_type 35）但 JSON 只有
`MID360`；SDK 的 handle 与按 IP 手工拼接的字节序不一致；Mid-360 非重复扫描下
`frame_cnt` 无效导致帧永远不发布。另有 IMU 加速度单位差异。

Decision:
- 生成 JSON 同时写入 `"MID360"`（dev_type 9）与 `"Mid360s"`（dev_type 35）；
  缺少对应段时 SDK 会在检测阶段直接返回，不触发 InfoChange；
- `ipv4_to_handle` / `handle_to_ipv4` 使用 `inet_pton` / `inet_ntop`，
  handle 即 `sockaddr_in::sin_addr.s_addr`；InfoChange 仍按 serial/IP 回退匹配，
  并覆盖为 SDK 的实际 handle；
- 新增 `LidarConfig::frame_duration_ms`（默认 100 ms）；帧边界为
  `frame_cnt` 变化、`udp_cnt == 0` 或时间窗口到期；
- Livox IMU 原始加速度单位 g，驱动乘以 `9.80665` 转为 HAL 约定的 m/s²；
- 默认 JSON 使用**单播**（不写 `multicast_ip`），组播作为可选自定义配置。

Reason:
- 设备类型键与 handle 表示是 SDK 的硬约束，靠猜测或手工字节序会静默失败；
- 非重复扫描没有可靠帧号，时间窗口是唯一稳定的切帧方式；
- 单位统一在驱动边界完成，避免上层误用 g；
- 单播避开网桥 IGMP/组播转发问题，部署更稳。

Alternatives:
- 每个机型单独维护 JSON：可用，但驱动在启动前不知道设备型号；
- 用 `frame_timeout_ms` 兼作时间窗口：语义混淆，且空闲超时可能更长；
- 在 HAL 保留 g：会让 ROS `sensor_msgs/Imu` 等消费者得到错误量纲。

Rejected:
- 只写 `MID360` 并让 Mid-360s 走默认配置；
- 在回调里按 `(a<<24)|...` 解释 handle；
- 仅依赖 `frame_cnt` 切帧；
- 把 IMU 原始 g 直接透传给上层。

---

## Decision

Date: 2026-10-20

Context: 手动测试需要观察驱动长时间取流是否稳定。原 `diesel_livox_dump` 必须先在内存里
攒满 N 帧再一次性写 PCD，帧数一大就吃内存，也看不到实时进度；PCD 头要求预先声明
`WIDTH`/`POINTS`，天然不适合不定长流。

Decision:
- 新增 `--stream`：点云逐点写 stdout，每行 7 列
  `frame x y z intensity time_s line`，首行 `#` 表头；每帧 `fflush`；
- 每帧统计（seq / 点数 / 间隔 / 帧率）与收尾汇总写 **stderr**；
- `--stream --frames 0` 表示持续输出；`SIGINT` / `SIGTERM` 只置标志，
  由主循环收尾并打印汇总；
- 管道 `EPIPE`（下游如 `head -1` 提前关闭）视为正常结束，退出码 `0`；
  其他写失败（如磁盘满）退出码 `7`；
- 流式模式**不写** PCD/PPM，点云不累积在内存；
- `--self-test --stream` 复用同一写出路径，使格式可在无雷达时验证。

Reason:
- 行式文本流不需要预先知道总点数，适合不定长、可持续的测试场景；
- 统计走 stderr 才能让 stdout 直接被管道/解析器消费；
- 逐帧 flush 让 HIL 观察到的输出节奏与传感器一致；
- 区分 EPIPE 与真错误，避免管道用法被误判为失败。

Alternatives:
- 每帧写一个 PCD 文件：管道场景不友好，还会堆积大量文件；
- 二进制流：带宽更省，但无法用 `head` / `awk` 直接检查；
- 让 `--frames N` 兼作持续模式：`N` 语义不清，容易误用。

Rejected:
- 在 stdout 混入统计日志（破坏下游解析）；
- 依赖 SIGPIPE 默认行为终止进程（管道关闭被判成失败）。

---

Date: 2026-10-20
Title: 雷达网络自举（NM 优先 + polkit helper）与参数注入读回
Status: accepted
Context: 比赛现场重配雷达链路要操作手手工 `sudo ip link set ... master br-lidar`，
既慢又易错；本机 NetworkManager 还会在几秒内拆掉手工创建的 slave 关系，
桥变成空的、抓包为 0。雷达参数（IP / 安装姿态 / 主机端口）此前只能改 JSON，
改错 IP 会直接失联且无法从雷达侧读回验证。

Decision:
- 新增 `diesel_platform::net`：只读 `probe_topology()` → 纯函数 `plan_link()` →
  `ensure_link()` 执行，失败按逆序回滚；
- 后端**NetworkManager 优先**（创建 `diesel-<iface>-slave` profile，重启保留），
  无 NM 时回退 rtnetlink；两者都实现同一 `NetBackend` 接口，可 mock；
- 特权不用 setuid：`diesel-net-helper` 装到 libexec，polkit 动作
  `org.diesel.netconfig.bootstrap` 用 `exec.path` 只放行该程序，参数白名单在工具内；
  可选 `60-diesel-netconfig.rules` 让 `diesel` 组免密；
- 雷达参数注入走 `LivoxControl`：总尝试 3 次、间隔 100 ms、单次等待 800 ms；
  只对 kTimeout/kSdkError/kBusy/kNoData 重试；
- 写参数后**必须读回**：`QueryLivoxLidarInternalInfo` 解析 `kKeyLidarIpCfg`
  并比对；`diesel_livox_config` 默认 `--dry-run` 只读，`--set-lidar-ip` 显式才改。

Reason:
- NM 是这台机（也是大部分桌面 Ubuntu）真正的网络配置权威，绕过它必然被拆；
- polkit + 参数白名单把 root 能力收敛到一个程序，比 setuid 更容易审计；
- 现场改 IP 一旦写错就无法再连上，读回校验是唯一可靠的防线；
- 纯函数规划 + 假后端让"顺序/幂等/回滚"可以在没有 root 的 CI 里测。

Alternatives:
- 直接 `sudo ip link`（现状）：被 NM 拆掉，且要求操作手会敲命令；
- setuid helper：审计面大、升级易出漏洞；
- 只靠 netlink：桌面机上与 NM 打架；
- 只改 JSON 不读回：无法确认雷达真的接受了新 IP。

Rejected:
- 让 helper 接受任意 shell 命令（提权面过大）；
- 自动改写雷达 IP 而无显式开关（失联风险不可接受）。

## 2026-10-20 流式输出独占 stdout

Background:
- Livox SDK2 的 console 日志写 fd 1；`diesel_livox_dump --stream` 实机输出里混入 18 行
  `[console] [info] ...`，管道消费方无法直接解析。

Decision:
- 流式模式启动时 `dup(STDOUT_FILENO)` 保存真实 stdout，`freopen("/dev/null", "w", stdout)`
  把 fd 1 让给 SDK 日志；点云与表头一律用 `write_all()` 写到保存的 fd（`g_stream_fd`）；
- 非流式模式保持原样（日志与 PCD/PPM 汇总都在 stdout）。

Consequences:
- 管道输出纯数据；`| head -1` 的 EPIPE 仍按正常结束（exit 0），真写失败 exit 7；
- 代价：流式模式下看不到 SDK 日志（需要时改用非流式或抓包）。

Alternatives:
- 配置 SDK 静音日志：SDK 头文件未暴露稳定的运行时关闭接口，且日志行跨多个模块；
- 点云改走 stderr：会与统计争用同一通道，违背既有约定。

Rejected:
- 依赖 `2>/dev/null` / `stdbuf` 等调用方约定（工具自身应保证输出契约）。

## 2026-10-23 海康 MVS 驱动接入与封装方案

> 已在 2026-10-24 落地，实施细节见本文末条「2026-10-24」。

Background:
- M7/M8（`diesel_platform_driver_hikvision`）尚未开工，但 HAL 已落地、Livox 驱动已给出
  可复用的「SDK 隔离 + core/backend 拆分」范式；需要先定方案再动手，避免重演
  `sp_vision_25/io/hikrobot/` 的做法（默认取第 0 个设备、驱动内 Bayer→RGB、
  按 VID/PID 盲 reset、`capture_stop()` 中途 return 漏 Close/Destroy）。

Decision:
- SDK 隔离沿用 Livox：驱动只依赖 `detail::MvsApi` 虚接口，
  `src/hikvision/mvs_api_real.cpp` 是唯一 include `MvCameraControl.h` 的翻译单元；
  公共头只出现 HAL 类型。`get_frame()` 返回 `unique_ptr<FrameView>`，
  把「SDK 缓冲必须归还」变成 RAII。
- 取流模型与 Livox 不同：`MV_CC_GetImageBuffer` 是阻塞调用，取流线程即生产者，
  链路为 `GetImageBuffer → memcpy 到 FramePool → FreeImageBuffer`（同线程），
  不需要原始包环与解析线程；超时 100 ms 属正常控制流，不用 `sleep` 轮询。
- 时间戳只用 `nDevTimeStampHigh/Low` + 标定偏移和/或主机接收时刻；
  `nHostTimeStamp` 注释只写 "Timestamp generated by host"、单位未定义，一律不用。
  设备 tick 频率读不到时 `device_tick_frequency_hz = 0`，`sync` 退到
  `kHostReceive`/`kNoSync`，不伪造设备时间。
- 像素格式仍只交 8 位 Mono/Bayer 原始平面（`is_supported_pixel_format()` 已限定），
  Bayer→RGB 属视觉层；不做 `libusb_reset_device`，异常只置 `kError`，恢复由
  `recover()` 重新枚举重开。
- SDK 分发：闭源二进制不进本仓，统一放组织私有仓 `ZQU-Foray/mvs-sdk`
  （private，SDK V4.8.0.3，pin `b55df46`）。消费方按 Livox 范式 pin commit，
  不引用分支（元仓 `diesel_ws/.repos` 已 pin `third_party/mvs_sdk`）；该仓同时提供
  `find_package(MVS CONFIG)`、`scripts/install.sh` 与 `scripts/install-plugins.sh`，
  消费方只需 `DIESEL_MVS_ROOT` 或 `CMAKE_PREFIX_PATH`。传输层插件
  （`libMvUsb3vTL.so` 等）**不入库**：由 `install-plugins.sh --package <官方包>`
  从海康安装包按架构补齐，`make-bundle.sh` 可打成 tar.gz 离线分发；
  udev 规则与客户端工具仍只来自官方安装包。缺失插件时表现为枚举正常但打不开设备。

Consequences:
- mock 测试可在无 MVS 的机器上覆盖生命周期、配置顺序与时间换算；
  `DIESEL_BUILD_DRIVER_HIKVISION=ON` 找不到 SDK 时直接 `FATAL_ERROR`。
- 代价：软件触发只有「配置」没有「触发」出口（HAL `Camera` 没有
  `trigger_once`），首期只支持自由运行与硬件触发。
- 落地前必须先补 HAL 参数缺口：`camera` schema 与 `bind_camera_config()` 未映射
  `device_to_host_offset_ns` / `exposure_to_host_latency_ns`，
  `camera.trigger_debounce_us` 有键无赋值。

Alternatives:
- 直接包 `MV_CC_*` 函数指针表（不用虚接口）：与 `LivoxApi` 风格分裂，mock 更难写；
- 复刻 Livox 的原始包环 + 解析线程：海康没有回调线程，多一层队列纯属浪费；
- 驱动内做 Bayer→RGB：把视觉依赖塞进 HAL 层，且违反「只交原始像素」。

Rejected:
- 直接把 SDK 缓冲交给消费者（零拷贝直通）：MVS 未承诺跨线程释放，
  消费者忘记 Free 就是句柄泄漏；
- 用 `nHostTimeStamp` 当帧时间：单位未定义，等于静默引入未知量纲。

---

## Decision

Date: 2026-10-23

Context: `FramePool::try_acquire_latest()` 声明为 `noexcept`，内部却调用
`shared_from_this()`；帧池未被 `std::shared_ptr` 持有时它抛 `bad_weak_ptr`，
越过 `noexcept` 边界直接 `std::terminate`。类文档只要求「必须 make_shared」，
接口没有强制（PR #1 review）。

Decision:
- 保留 `noexcept` 与 `FrameLease<T>` 返回类型，不改成 `Result<FrameLease<T>>`；
- 用 `weak_from_this().lock()` 建立自引用，且放在槽位 `compare_exchange`
  之前：失败时返回空租约，槽位状态不被改动，已发布帧不会卡在 `kReading`；
- Debug 构建用 `assert` 报告误用；Release 降级为空租约，不中止进程；
- 测试双构建覆盖：Release 验证降级与槽位状态，Debug 用 death test 验证断言。

Reason:
- 通用错误类型决策已定「HAL 公共 API 不抛异常」，热路径也不能引入异常；
- 换 `Result` 属于破坏性接口变更，要同步全部驱动与测试；而且「无帧可读」
  与「误用」对外都只能表现为空租约，调用方无法也不应区分；
- 契约违反属于编程错误：开发期断言暴露，生产期不能因此 terminate。

Alternatives:
- 只加 `assert`：Release 下仍会 terminate，失去降级保护；
- 静态工厂 `create()` + 私有构造：能从接口强制，但破坏现有
  `std::make_shared<FramePool<T>>` 用法，留到确有需要时再评估。

Rejected:
- 继续调用 `shared_from_this()`：违反契约时进程直接终止，与 `noexcept`
  声明和「公共 API 不抛异常」的约定冲突。

---

## Decision

Date: 2026-10-19

Context: 需要将 PC 端 USB CDC 设备访问与视觉算法、RoboLink 消息语义分离，
并在未连接硬件时验证基础生命周期。

Decision: 在平台仓建立独立的 `UsbCdcPort` 设备层及无硬件测试；设备层只管理
路径与文件描述符，不处理云台目标或协议帧。

Reason: 平台仓 README 将 USB/串口归为下行设备抽象；无硬件测试可验证
打开失败、重复打开、关闭后重开，而不驱动执行器。

---

## Decision

Date: 2026-10-21

Context: `diesel_interfaces` 的 `dev` 分支消息表为空，RoboLink 仅在候选文档分支；
两者的时间戳与消息号约定冲突，电控公开分支未见 RoboLink 解析器。

Decision:
- 先验证与协议无关的 USB CDC 原始字节通道；随后按候选 RoboLink 文档**离线**实现
  帧与消息载荷编解码，供 Draft PR 评审，不接入真实控制路径；
- 双组确认帧格式、消息表、姿态反馈与失联动作后，再按正式契约调整；
- 视觉内部角度保持 rad，按组长答复在协议适配边界转 deg——后续（2026-10-24）
  改为线上直接使用 rad，见下文；
- 候选实现落在 `diesel::platform::link`：`usb_cdc_port` · `robolink_crc` ·
  `robolink_frame` · `robolink_frame_parser` · `robolink_codec` ·
  `robolink_byte_channel` · `robolink_host_link`，同包 `link` target 导出
  `diesel_platform::link`。

Reason: 字节传输通过不代表下位机理解帧，更不能据此驱动云台或发射机构。

Verification: 零槽保活帧用独立 `zlib.crc32` 黄金字节核对；它只证明 PC 侧按该候选
格式组帧，不证明 MCU 固件识别或链路已联通。

Frame parser: 接收层按字节流缓存任意读块，依候选格式的 Magic、头字段、长度和 CRC
提取原始完整帧；不在此层解释 `CONTROL_SNAPSHOT` 或 `SYSTEM_STATUS`。坏头从魔数
第二字节重扫，CRC 失败按候选规范丢弃该帧。解析器通过离线切分与恢复测试，
不代表实机收发已验收。

Message codec: 平台仓承载候选协议的显式小端序列化，实现零槽/单槽/多槽帧，
以及控制快照、状态、握手、心跳、确认与错误载荷；不依赖 `diesel_auto_aim`
的内部类型。`RoboLinkByteChannel` 只保留一帧待发送并处理部分写入，
不自动启用射击或控制。主机侧握手、心跳、状态回读、超时和重开已离线测试；
发送频率验收、姿态反馈和实机联调仍未完成，不能据此宣称实机通讯闭环。

Protocol audit: 2026-10-22 对照候选文档 §2.1/§3.1，修正握手、确认和错误消息的
槽位类标志；PC `HELLO` 显式声明支持的消息能力位。控制帧的 Frame Seq、
Message Seq 与 Control Seq 统一由主机链路分配，避免与心跳帧独立计数而冲突。
离线测试仍不能证明 MCU 端已接入此协议。

Update (2026-10-24): 按最新对接口径，云台目标角线上单位由 deg 改为 rad；
平台控制字段与自瞄适配层同步更名，取消 rad→deg 转换。下位机将以四元数反馈姿态，
但现有 RoboLink 消息表缺少对应布局；未收到消息类型、分量顺序、坐标系和时间戳
定义前，不臆造线上四元数载荷。以上仍待电控逐字节对账与实机验收。

Update (2026-10-24): `diesel_interfaces` PR #2 已合入 v0.2 候选契约，明确
0x30 `GIMBAL_ATTITUDE` 的 36 B 载荷、`w,x,y,z` 顺序、云台系到世界系及采样时刻。
平台接收链新增能力位声明、字段解码与最新姿态缓存；无效位保留给消费者判断，
不在平台层做坐标变换。仍需与 MCU 固件逐字节对账和实机验收。

Follow-up: 接收缓存同时保存 MCU 帧头发送时刻和 PC 本机接收时刻，避免仅保留
IMU 采样时刻后无法按 v0.2 §4.8 做时间对齐；这些时间属不同钟域，不在平台层
直接相减。`SYSTEM_STATUS` 未知安全状态按 v0.2 §4.6 降级为控制失联。
---

## Decision

Date: 2026-10-24

Context: 落地 `diesel_platform_driver_hikvision` 时，`CameraConfig::width/height` 的
「0 表示保留设备当前分辨率」在 `mvs_nodes.cpp` 被实现成无条件下发，实机 open 直接
返回 `MV_E_GC_RANGE`（0x80000102）；同时 `MV_CC_GetImageBuffer` 的
`MV_FRAME_OUT` 必须原样归还才能释放缓存，而 HAL 的 `FrameView` 只暴露数据指针。

Decision:
- `Width`/`Height` 与其它几何字段一样走「非 0 才下发」，实际分辨率一律以
  `configure_locked()` 的读回值为准，并据此决定帧池槽位与单帧字节数；
- `RealFrameView` 保存整个 `MV_FRAME_OUT`，`free_frame()` 值拷贝后交给
  `MV_CC_FreeImageBuffer()`，与 `MV_CC_GetImageBuffer()` 严格同线程配对；
- 设备描述里没有可序列化的句柄载体，`enumerate()` 把原始 `MV_CC_DEVICE_INFO`
  按 serial 缓存，`create_handle()` 未命中时重新枚举一次；
- `MV_FRAME_OUT_INFO_EX::fExposureTime`/`fGain` 只有开启 chunk 才有值（默认恒 0），
  帧内值为 0 时退回 `open()`/`apply()` 读回的最近一次节点值，不做推测。

Reason:
- 0 是 HAL 约定的「保留原值」哨兵，裸写既失败又会让「不带分辨率的配置」永远打不开；
- 帧缓存的归还契约绑定 `MV_FRAME_OUT` 的全部字段，只存 `pBufAddr` 无法正确释放；
- 现场 DHCP 会让 IP 在枚举与创建之间变化，缓存未命中重枚举比让用户重试更可靠；
- 曝光/增益为 0 会让上层误以为「零曝光」，而设备当前值总是已知的。

Alternatives:
- 用 `MV_CC_GetIntValueEx` 先读范围再写：仍挡不住 0 非法，且多一次 IPC；
- 让 `FrameView` 暴露 `void*` 或 MVS 类型：破坏「公共头无 SDK 类型」的隔离约定；
- 缓存 `MV_CC_DEVICE_INFO*`（指针）：枚举列表是调用方栈变量，`MV_CC_EnumDevicesEx2`
  返回后即失效，必须值拷贝。

Rejected:
- 无条件写 `Width`/`Height`：实机验证失败（0x80000102）；
- 用 `nHostTimeStamp` 做时间基准：MVS 未定义其单位，只能留作诊断。

## 2026-10-25 `--view` 的信号归属与预览亮度排查

Date: 2026-10-25

Context: `diesel_hikvision_dump --view` 在 `kill -TERM` 后不退出，进程挂住导致
MV_CC_OpenDevice 返回 `MV_E_ACCESS_DENIED`（0x80000203）；同时现场反馈预览窗口
「有画面但很暗」，需要判断是渲染链路丢亮度还是相机曝光不足。

Decision:
- `tools/viewer.cpp` 在 `SDL_Init` 之前设 `SDL_HINT_NO_SIGNAL_HANDLERS=1`，
  停止语义交回 `camera_dump.cpp`：自己 `std::signal()` 装 handler、置
  `volatile std::sig_atomic_t` 标志，主循环据此退出并执行 `stop()` + `close()`；
- `--view` 的亮度问题按「设备侧参数」处理，新增 `--exposure-auto` / `--gain-auto`
  让设备跑 `Continuous`，并在两者与 `--exposure-us` / `--gain-db` 之间做互斥清空；
- 不实现软件端自动提亮（gamma/直方图拉伸）：该窗口用于判断现场视场与对焦，
  篡改亮度会让曝光调试失去基准。

Reason:
- SDL 默认的 SIGINT/SIGTERM handler 只推一个 `SDL_QUIT` 事件而不终止进程，
  阻塞的 `MV_CC_GetImageBuffer` 期间该事件迟迟不生效，于是进程挂着、设备不释放；
- 2026-10-25 实测同一场景：手动 5000 µs/0 dB 原始帧平均灰度 27，自动曝光收敛
  7460 µs/9.3 dB 后平均灰度 94，且手动曝光线性生效
  （1000→4.9、5000→27.4、20000→104.4、60000→193.2，均丢弃 8 帧后取样），
  说明偏暗是曝光不足，`convert_bayer8()` 与 `SDL_RenderCopy` 没有亮度损失
  （合成棋盘帧逐点核对为 (40,40,40)/(220,220,220)）；
- 自动模式下同时下发手动值会让设备按自动曲线忽略手动值，现场表现为
  「设了曝光但画面不变」，所以解析时互斥清空。

Alternatives:
- 让 SDL 处理信号、在 `pump()` 里读 `SDL_QUIT`：仍要求事件循环被调用，
  首帧到达前或阻塞读期间无法响应；
- 用 `SDL_QUIT` 之外的自定义事件：同样绕不开阻塞取流；
- 预览窗口自动拉伸亮度：掩盖真实曝光，调试时反而误导。

Rejected:
- 只加 `--exposure-us` 的文档提示、不改工具：现场仍需自己试参数，
  且「设了但不生效」的自动模式陷阱没有出口；
- 在 `Viewer::show()` 里做 per-frame 直方图均衡：每帧 720×540 的统计开销会
  挤占 126 Hz 的取流节奏，且与「看真实画面」的目标冲突。

## 2026-10-25 设备网络自举：MTU 进后端、跨桥默认拒绝、编排上移

Date: 2026-10-25

Context: Hikvision GigE 相机要求「插上相机 → 一条命令 → 出图」，但网络编排
锁在 `diesel_lidar_up` 内部，相机无法复用；全仓此前没有任何 MTU 能力，而
`br-lidar` 与 `br-camera` 会同时存在，旧的 `set_slave` 会静默把物理口从
另一个桥抢走，导致另一台设备无声掉线。

Decision:
- MTU 作为一等能力放进 `NetBackend::set_mtu` 与 `NetIntent::mtu`，NM 写
  `802-3-ethernet.mtu`、netlink 写 `IFLA_MTU`，探测侧由 sysfs 读入
  `InterfaceInfo::mtu`（读不到为 0，表示未知而不是 1500）；
- `plan_link` 的动作序把 MTU 放在 `set_up` 之后、地址之前，且物理口先于网桥
  （Linux 要求 slave MTU ≥ master）；MTU 失败只记 warning 不阻断；
- 物理口已属另一桥时 `plan_link` 默认返回 `kInvalidArgument`，
  `allow_reassign_master` / `--allow-reassign-master` 才放行；
- 把 `diesel_lidar_up` 的 bootstrap 段上移到 `net/bootstrap.hpp`，雷达与相机
  共用同一套 pkexec/就绪判定/退出码映射；相机独占 `br-camera`，不与雷达共桥；
- 相机地址按 RFC 3927 规划：桥上已有 `169.254/16` 就复用，否则取
  `169.254.x/16`；固定 IP 相机取同 `/24` 的 `.1`（冲突用 `.254`）；
- USB3 只做可见性检测并打印 TODO，协议级自举留到后续单元
  （2026-12-12 已由原生控制通道实现，见本文档「2026-12-12 USB3 Vision 控制通道脱离 MVS」条）。

Reason:
- MTU 失败不阻断：2026-10-25 实测 720×540@125 Hz 在 1500 下可正常出图，
  9014 是推荐值；若把 MTU 当硬门槛，不支持巨帧的 USB 网卡会直接挡住取流；
- 跨桥默认拒绝：现场两个桥各自承载一台设备，静默抢占的代价是另一台设备
  掉线且没有提示，比多敲一个开关危险得多；
- 编排上移：雷达与相机的差异只在地址规划与驱动启动，探测/规划/授权/回滚
  完全同构，复制一份必然分叉；
- 相机独占桥：nmcli 拉起桥会短暂断链，共桥会把雷达的取流一起震断。

Alternatives:
- 在 `diesel_hikvision_up` 里复制一份 lidar_up 的 argv 拼装：短期快，但
  helper 参数、退出码、pkexec 语义会随两边演进分叉；
- 把 MTU 直接放进 `set_up` 的参数：会破坏 `set_up` 的幂等语义，也无法表达
  「物理口与网桥分别设置」；
- 让相机复用 `br-lidar`：省一个桥，但 NM 激活桥时的链路抖动会同时影响雷达。

Rejected:
- 跨桥静默抢占：已发生过雷达口被抢的现场风险，不能再保留；
- 在相机工具里用 shell 调 `ip link set mtu`：绕过 polkit 白名单与回滚；
- USB3 先做半套控制通道：没有 USB3 Vision 协议栈时只能猜寄存器，
  不如明确 TODO 并保持可检测。

Update (2026-12-12)：本节「USB3 只做可见性检测并打印 TODO，协议级自举留到后续单元」
与 Rejected 第 3 条的前提（没有 USB3 Vision 协议栈）**已不成立**：协议级控制通道
（GVCP + ABRM + manifest + GenICam 节点读写）已在 `pref/usb3-vision-native` 落地并通过
真机 HIL，见本文档「2026-12-12 USB3 Vision 控制通道脱离 MVS」条。Rejected 的结论仍有
约束力——**不得靠猜寄存器扩展字段**，字段表以 t1/t2 实测与 U3V 1.0 为依据；
GVSP 取流仍未实现（S4），`--transport usb3` 的现状不再是「只枚举 + TODO」。

## 2026-10-25 目录布局与包命名规范化（src/ 布局 + `_core` 更名 + 资产归位）

Date: 2026-10-25

Context: 三个包平铺在仓根，核心包目录名与仓名同为 `diesel_platform`，路径出现
`diesel_platform/diesel_platform/include/...` 的 stutter；`tools/` 在 core 里指 C++ 特权
helper、在 `diesel_localization` 里却指 Python 包；polkit 资产埋在 `deploy/` 无统一落点。
`diesel_localization` 同期已采用「仓根 = 空间根 + 包平铺」的另一套命名（`_core` 后缀），
两仓规则不一致。

Decision:
- 仓根作为 colcon 空间根，**全部源码包迁入 `src/`**；仓根只保留文档五件套、`docs/`、
  `.github/` 与构建产物目录（`build/`、`install/`、`log/`，不入库）；
- 核心包更名 `diesel_platform` → **`diesel_platform_core`**：`package.xml` 名、CMake
  `project()`、包配置导出文件名（`diesel_platform_coreConfig.cmake` / `…Targets.cmake`）
  同步；两个驱动改为 `find_package(diesel_platform_core REQUIRED)`；
- **导出命名空间保持 `diesel_platform::core|hal|net|driver_*` 不变**，驱动与下游的
  `target_link_libraries` 无需修改；
- 包内骨架固定：`include/ src/ test/ cmake/ launch/ config/ scripts/ apps/ data/`；
  C++ 可执行小工具统一进 **`apps/`**（core 的 `diesel_net_helper.cpp` 与两个驱动的
  `camera_dump` / `camera_up` / `viewer` / `livox_dump` / `livox_config` / `lidar_up`）；
  非源码资产（polkit 动作与免密规则）进 **`data/polkit/`**；
- 新增 CI 作业 `dir-layout`：校验「包不得平铺在仓根」「`src/` 下包名与目录名一致」
  「工程包必须有 `include/` 与 `test/`」「包内不得再用 `tools/`」（脚本类包豁免）。

Reason:
- 包名与仓名相同会让 `repo/repo/` 路径在所有日志、`install/` 树、报错栈里重复出现，
  而仓内已无第二个同名实体可作为区分；
- 与 `diesel_localization` 的 `_core` 后缀对齐后，两仓「核心包叫什么」不再是一个需要
  现场决策的问题；把规则写进 CI 才能防止下次又漂；
- `tools/` 一词同时表示「C++ 可执行小工具」和「Python 离线工具包」，是本仓与
  localization 之间最容易误读的一处；按「可执行 → `apps/`，脚本包 → `_tools`」切分；
- polkit 动作与免密规则属于安装资产而非源码，放进 `data/` 后 `install` 规则与
  `tree.md` 都能一句话说清其归属；
- 命名空间不动是刻意取舍：`diesel_platform::hal` 已被两个驱动和后续 ROS 适配层引用，
  为一次目录重构改它，收益小于让下游全部改链接。

Alternatives:
- 保持包平铺、只把核心包改名：解决 stutter 但 `src/` 缺失，构建产物与源码仍在同一层；
- 同时把命名空间改为 `diesel_platform_core::`：语义更自洽，但要改全部驱动与下游链接，
  且 ament 生态里「包名 ≠ 命名空间」很常见；
- 把 `net` 子系统拆成独立包 `diesel_platform_net`：当前 6 个源文件、单一 owner，
  拆分只为名字好看，不值得多一次跨包链接与版本协调。

Rejected:
- 继续用 `tools/` 承载可执行小工具（与 localization 的 `_tools` 包语义冲突，且
  `.gitignore` 里没有对应豁免规则）；
- 把 polkit 资产留在包根 `deploy/`（仓根已无 `deploy/` 约定，包内也无同类先例）；
- 让 `diesel_platform_core` 的库 target 同时改名为 `core`：收益仅是少一次前缀，
  却要让 core 内全部测试与 `diesel_platform::core` 别名一起动。

## 已确认遗留
- `package.xml` 的 `<license>` 仍为 `TODO`，等组织确认许可证（与本决策无关）。
- 黄金向量已进仓，但仍是「对账前」的候选稿；MCU 固件若改字段，须同步更新
  `src/diesel_platform_core/test/link/data/README.md` 的 sha256 与来源提交号。
- 实机联调前不得打开控制闸：`set_control_enabled(true)` 仅存在于调试构建（B5-4）。

## 2026-11-14 相机tick频率兼容与错误诊断（PR #6修订）

Context: PR #6基于命名迁移前的目录，且频率查询将所有失败静默降为0。
同时open成功路径会清除configure阶段累计的SDK错误，新增计数也无法被消费者看到。

Decision:
- 基于最新dev的Diesel目录复现修订，保留GigE/通用/旧节点的查询次序与uint32范围限制。
- 只将MV_E_SUPPORT视为预期兼容失败；其他失败保留次数和最后厂商码，非法数值单独计数。
- SDK诊断清零移到配置前，后备查询成功不清除此前异常。
- mock测试验证节点优先级、非法值回退、全失败和重开清零，无硬件操作。

Reason: 频率不可用可以降级，但现场必须区分型号不支持与实际读取错误。
不改变公共HAL接口、默认时间源或跨设备时钟语义。日期作为独立新条目记录，
不把本次修订插入2026-10旧条目造成时间歧义。

## 2026-12-05 RoboLink v0.2 协议对齐（B5 批次）

Context: PC 侧编解码与主机链路状态机只做过「编码后再解码」的往返测试，与
`diesel_interfaces` 的 v0.2 候选稿、`foray_mcu` 的固件实现之间有多处口径漂移：
载荷长度被要求精确相等（§7.1 要求「≥ 最小长度、超长截断读取」）、解码不校验消息体、
判活不分帧类型、没有控制安全闸、HELLO 能力声明与 ACK/ERROR 分支不一致、
`SYSTEM_STATUS` 校验严于协议、帧头时间戳时钟域未声明、黄金向量没有进仓。

Decision:
1. **载荷长度（B5-1）**：`payload_size_matches` 改为「≥ 每类最小长度」，逐类型：
   HELLO ≥ 26、HELLO_ACK ≥ 8、HEARTBEAT == 0、ACK ≥ 7、ERROR ∈ [2, 66]、
   SYSTEM_STATUS ≥ 28（≥ 52 时读诊断尾部）、CONTROL_SNAPSHOT ≥ 48、
   GIMBAL_ATTITUDE ≥ 36，其余类型拒收。PC **不解释** CONTROL 48 B 之外的扩展字段，
   按字节透传（固件 `pc_control_extended` 56 B 由此从「拒收」变为「接受」）。
   新增公开函数 `decode_control_snapshot_payload` 返回 `DecodedControlSnapshot{snapshot, raw}`，
   `raw` 保留完整载荷，供需要扩展字段的上层使用。
2. **消息体校验（B5-2）**：新增 `message_body_valid`，在 `decode_frame` 的槽位循环里执行；
   `encode_frame` 使用同一口径，**发送侧不得构造对端必拒的帧**。校验内容：
   保留位（CONTROL offset 46、SYSTEM_STATUS offset 7、HELLO_ACK offset 6..7、ACK offset 6）、
   枚举白名单（HELLO.device_type ∈ {0,1}、ACK.ack_state ≤ 3、ERROR/ACK.error_code ≤ 5、
   HELLO_ACK.status ≤ 2、HELLO.max_frame_bytes ∈ [96, 512]）、
   非有限浮点（只对 `flags` 位为 1 的子系统判定，位为 0 的字段按缺失处理，Q1=A）。
   HELLO 的 major/minor **不**在消息层校验——版本不一致是协商内容，由 HELLO_ACK status=1 告知。
3. **判活口径（B5-3）**：只有 0x10 `SYSTEM_STATUS` 与 0x30 `GIMBAL_ATTITUDE` 刷新判活计时；
   ACK/ERROR/HEARTBEAT 只表示「链路有字节」，不维持 Active。进入 Active 必须收到
   0x10 且 `safety_state == 1`；已在 Active 时 0x10 或 0x30 都能维持，但 0x10 明确给出
   `safety_state != 1` 时立即退回 Ready。Ready/Active 超过 500 ms 无状态帧即断链。
   握手阶段没有状态帧可依，改用「自上次合法接收 1000 ms」判失联。
4. **控制安全闸（B5-4）**：`queue_control` 在闸门关闭时一律返回 false（`last_control_error()`
   == "control gate disabled"），闸门默认关闭，只能由 `set_control_enabled(true)` 打开；
   该函数只在调试构建（`#ifndef NDEBUG`）中生效，发布构建恒为 false——**生产二进制没有打开闸门的
   代码路径**。不做运行时参数开关（Q3=A），避免联调期误开。
5. **能力分支（B5-5）**：PC 的 HELLO 不再声明 CONTROL_SNAPSHOT 能力位（位 32），只声明
   HELLO/HELLO_ACK/HEARTBEAT/ACK/ERROR（位 1、2、3、4、5）与 GIMBAL_ATTITUDE（位 48）。
   收到 MCU HELLO 后：解析失败 → ERROR(LENGTH_MISMATCH)；`device_type != 0` → ERROR(DIRECTION)；
   major ≠ 2 → HELLO_ACK(status=1 INCOMPATIBLE)；能力无交集 → HELLO_ACK(status=2 NO_CAPABILITY)；
   否则 HELLO_ACK(status=0)。HELLO_ACK 非 0 时停留 HelloPending 并按退避重发。
6. **SYSTEM_STATUS 放宽（B5-6）**：只对 §4.6 明确写出的 offset 7 保留字节拒收；诊断尾部
   offset 23 / 47 / 48..51 与未知枚举值按协议忽略或映射（未知 mode→SAFETY、未知 source→NONE、
   未知 safety_state→控制失联），不再整帧拒收。
7. **帧头时间戳时钟域（B5-7）**：`TIMESTAMP_US` 一律来自 `step(now_ms)` 传入的单调毫秒时钟，
   以 `now_ms * 1000` 写入；收到 0x30 时原样保留对端时间戳，同时记录本地接收时刻
   `received_at_ms`，两者分开存放。`now_ms` 回退视为时钟违约，直接断链重建。
8. **黄金向量入测（B5-8）**：`foray_mcu/test/data/robolink/golden_v0_2.txt`（sha256
   `4a320bf1…c3755f`）原样拷贝到 `src/diesel_platform_core/test/link/data/`，
   新增 `RoboLinkGoldenVector.*` 5 个用例逐条断言「应受/应拒」与关键字段。
9. **`queue_control` 契约（B5-8）**：内部仍可能抛 `std::invalid_argument`，但公开契约是
   bool：全部异常收敛为 false，原因写入 `last_control_error()`（Q5=A）。
10. **握手退避（Q2）**：初始 500 ms、×2、上限 5 s，收到任意合法帧重置。
    常量 `kHelloPendingInitialDelayMs` / `kHelloPendingMaxDelayMs`，构造里不得出现裸数字。
    数值来源：§5.1 判活周期 500 ms 的整数倍，保证退避不会与判活周期错拍；
    可在实机联调中调整，改动只动这两个常量。

Reason:
- PC 侧拒收固件合法帧比收下未知扩展字段更危险：`pc_control_extended` 56 B 一旦被拒，
  整帧（含同一帧内的状态反馈）都会被丢弃；§7.1 的「超长截断读取」正是为此。
- 消息体校验放在 `decode_frame` 而同时作用于 `encode_frame`，两侧口径唯一，避免
  「本机能发、对端必拒」。
- 判活只认状态类帧，是因为 ACK/HEARTBEAT 只证明 USB 还在，不证明 MCU 的状态机还活着；
  只凭 ACK 维持 Active 会让 PC 在 MCU 已停发状态时继续下发控制。
- 安全闸默认关闭 + 编译期放行，是「默认安全、联调需显式构建」的最小代价方案。

Alternatives:
- 长度精确相等 + 白名单扩展长度：每次固件加字段都要双端同步改表，实机联调必然踩坑；
- 消息体校验只放接收侧：发送侧仍能构造非法帧，问题会推迟到对端才暴露；
- 安全闸做运行时参数（ROS 参数/环境变量）：联调期误开的风险高于便利性（Q3）；
- `queue_control` 改为 `throw` 或返回错误码枚举：调用方已有 bool 契约，改动面大而收益小（Q5）。

Rejected:
- 把 NaN 校验推广到所有浮点字段：未启用子系统的字段可能是未初始化垃圾值，会误拒合法帧（Q1）；
- 用 ACK 或 HEARTBEAT 维持 Active 并另加宽限：与 §5.1「状态帧 500 ms 周期」口径冲突；
- 在消息层校验 HELLO 的 major/minor：版本不一致要走到 ACK 协商，而不是静默丢帧。

测试计数口径（B5-4 的必然结果，不是回归）：
- 依赖「闸门可放行」的 2 条用例——`RoboLinkHostLink.HandshakeStatusControlAndTimeout`、
  `RoboLinkHostLink.InvalidSnapshotReturnsFalseInsteadOfThrowing`——在 Release（`NDEBUG`
  定义）下调用 `GTEST_SKIP()` 自检跳过，Debug 下照常执行。
- 因此 `ctest` 计数为：**Debug（!NDEBUG）= 全绿 N/N；Release（NDEBUG）= 全绿 N/N，
  其中上述 2 条显示为 Skipped**（CTest 计数把它们算作 passed，另在
  「The following tests did not run」列出）。CI 的 Release 矩阵出现这 2 条 skip 属于预期，
  把「Release 少 2 条」当回归会误报。
- 任何成员报「全绿」须给出构建类型与 `passed / failed / skipped` 三个数；Release 下的
  skip 必须在交付里明确列出。
- 安全语义不变：Release 下 `set_control_enabled` 仍是空操作、`control_enabled_` 恒 false，
  生产二进制没有任何放行控制帧的路径。

**协议原文 vs 项目决策（补记，B8 批次）**：第 3 条「判活只认状态类帧」是**本项目的收紧
决策，不是 §5.1 原文**。§5.1 原文只要求「任一方向 500 ms 内无**任何**合法帧即断链」；
本项目把「任何合法帧」收紧为「MCU → PC 的 STATUS 类帧」，理由是 ACK/HEARTBEAT 只证明
USB 还在、不证明 MCU 状态机还活着（见上方 Reason）。因此：

- 500 ms 这个数值**来自协议 §5.1**，可以标 §5.1；
- 「只认 STATUS 类」这个口径**来自 B5 决策**，引用时标 decision.md 本条，不得挂到 §5.1 名下；
- 代码注释里同一句同时承载两者时（如 `src/diesel_platform_core/src/link/robolink_host_link.cpp`
  顶部那行「§5.1：500 ms 内无合法 STATUS 类帧即断链」）属于错误归属，B5 批次已关闭，
  留待后续统一处理时按本段改写——**不要在文档里把它当作协议原文引用**。

**`§x.y` 引用登记规则（B8 批次立）**：代码注释（`.cpp` / `.hpp` / `.h`）中出现的**任何**
`§x.y` 协议章节号，必须先在 [docs/robolink_spec_pin.md](docs/robolink_spec_pin.md) 的对照表
登记「行号 + 逐字摘录」，未登记的 § 号**不得**出现在注释里；写不出出处的数值只能写
「暂定值 / 联调确认」。规则同时抄录在 plan.md「测试计数口径」下方，供后续批次开工自查。

适用范围与已知欠账：该规则对 RoboLink 协议（`diesel_interfaces/protocol/robolink.md`）生效；
当前代码里已出现而对照表**尚未登记**的 § 号有 §2、§3、§4.4、§4.5、§4.8、§5、§5.2、§6、
§7.2、§8（以及 §4.1/§4.2/§4.6 的其它行），另有若干 § 号引的是本仓 `docs/*.md` 内部章节
（如 `camera_config.md` §3.3、`driver_hikvision.md` §7），不属于本规则对象，复核时以
「章节号前是否带文档名」区分。补齐登记表不在 B8 范围内，登记一个补一个。


---

## Decision

Date: 2026-12-07

Title: Livox 异步控制应答的 awaiter 生命周期（Issue #11）

Context: `livox_api_real.cpp` 把**栈上** `ControlAwaiter`/`QueryAwaiter` 的地址交给 SDK2 作
`client_data`，并在 `kControlTimeout`（800 ms）到期后直接返回，让栈帧随函数返回销毁。而 SDK2
给每条异步命令挂的超时是 `KDefaultTimeOut = 1000`（`livox_sdk2 v1.3.1 sdk_core/comm/define.h:42`），
扫描粒度 50 ms（`sdk_core/base/multiple_io/multiple_io_base.cpp:31-40`），到期必然回调一次
`kLivoxLidarStatusTimeout`（-4）。于是 800 ms 返回后，~1000 ms 那次回调会去锁一个已销毁的
`mutex`、写一块已销毁的栈（UB）。重试间隔 100 ms 又使下一条命令**复用同一栈址**，迟到通知被
新 awaiter 认领，造成「失败判成成功」或「成功被覆盖成失败」；`diesel_livox_config` 的写后读回
校验因此可能假通过。SDK 不提供取消接口（`seq` 不外露），迟到通知无法取消，只能在**本进程侧**
让它有确定归属。

Decision:
1. **`client_data` 的所有权归进程级 token 槽**，不归等待方。新增不依赖 SDK 的
   `src/livox/livox_control_await.{hpp,cpp}`：`AwaitRegistry` 持 `unordered_map<token, shared_ptr<State>>`，
   `State` 堆分配，由注册表与在途回调共同持有；`ControlWaiter` 只是等待方栈上的一个**句柄**，
   析构不影响 `State` 的生存期。`client_data` 传入的是 `&slots[token]`（`std::array<uint64, 256>`，
   进程级静态），回调只从中**读一个整数**、不做任何解引用，因此迟到的回调永远不会碰到已销毁的栈。
   token 从 1 起分配，0 保留为「无 token」，未知/已回收 token 只累加迟到计数。
2. **不采用「整数当指针传」**（`reinterpret_cast<void*>(static_cast<uintptr_t>(token))`）：
   该转换对非地址值是实现定义行为，ASan 等工具可能判为解引用非法地址。静态槽位数组给出同样的
   「永悬垂、纯整数、绝不为 0」性质，且行为完全定义。二者对外语义等价，测试不感知差异。
3. **本仓超时窗口必须大于 SDK 超时窗口**。`kControlTimeout = kSdkCommandTimeout(1000) +
   kSdkTimeoutPollGranularity(50) + 150 = 1200 ms`。余量 150 ms = 2 个扫描粒度 + 半个粒度，
   用于覆盖 SDK 定时器线程与回调线程的调度抖动。这样 SDK 在 ~1000 ms 投递的 -4 **落在本进程
   等待窗口内**，被正确的 token 收下并翻译成 `kSdkError`（`vendor_code = -4`）——迟到通知变成
   明确失败，而不是被下一条命令认领。`static_assert` 与单测 T4/`PreservesNegativeSdkStatus`
   共同守住这条关系。
4. **容量语义是「同时在途」而不是「累计」**（返工缺陷 #1）。`create()` 在 `[1, 256)` 里分配
   **最小的空闲槽号**，`states_` 里已有的槽号不复用；因此 256 是硬上限，但**永不累计**。
   实测：修复前进程累计到第 246 条命令就 `valid()==false`，12 处入口在**发命令之前**就失败，
   `LivoxControl::retry` 还会把它重试 3 次并报成「被雷达拒绝」；修复后在**逐条等待**
   （一次只有一条在途）的调用模式下连续 300 条全部成功，`live_count()` 封顶 64。保留窗口
   占用槽位，因此同时未完成命令的实际上限约 `256 - 64`；并发 300 条时有 109 条在**发命令前**
   被明确拒绝（`kSdkError`，不是静默失败）。
5. **槽位复用与代次号**（纵深防御，不是当前实现的安全性来源）。复用会打破「token 号唯一」这个旧前提，所以
   每个 `State` 带一个 `generation`（同一个槽每复用一次就加一，从 1 起，永不复位），
   槽内保存 `(generation << 32) | token`；回调读出 (token, generation) 后，要求注册表里
   该 token 的当前 `State` 的 `generation` **完全一致**才投递，否则只记迟到。迟到的旧回调
   不可能命中新一代命令，因为：旧 `State` 被 `sweep()` 移除时，对应的槽仍保留**旧代次**；
   复用该槽只发生在旧 `State` 已出表之后，且新命令登记时会写入**更高**的代次；旧回调读到的
   是登记时的那个整数（槽内容在一条命令的整个生命周期内只写一次，`client_data()` 不再改写），
   代次比对必然不等。实测中「跨代迟到」在当前实现里发生不了：`sweep()` 只在没有任何在途命令时
   回收，且只删已有定论的条目，所以被复用的槽对应的旧命令早已 `delivered`。这条比对的意义是
   **将来若放宽回收策略（例如改成按时间回收）也不会误投**，测试用 `probe` 式回放验证过
   （退役槽回放 300 条迟到通知，`accepted = 0`）。代次只用槽值的高 32 位，`State::generation`
   因此是 `std::uint32_t`，`create()` 有 `static_assert` 守住。
6. **回收策略（真实依据）**：`sweep()` 只在**没有任何在途命令**时回收，且只回收
   「完成序号比最新完成序号早 64 条以上」的条目；槽位将满时把保留窗口收缩到 8 条
   （`kRetainTokensUnderPressure`），保证命令不会因为诊断记录而注册失败。
   早先版本写的「SDK 按命令先后顺序判定超时、按 map 顺序取第一条到期命令」是**错的**，
   已按真实源码改写：`sdk_core/command_handler/general_command_handler.cpp:786-809` 的
   `CommandsHandle` 遍历 `commands_`（`std::map<uint32_t seq, …>`，按 **seq** 排序）把
   **所有** `now > 各自 deadline` 的命令一次性收集再逐条回调；`SendCommand` 也不在
   `commands_mutex_` 保护下（`:744-745` 调用 `SendCommand`，`:772-778` 才是 `AddCommand`
   加锁），所以**迟到通知可能乱序**。真正的安全来源是
   「`State` 从不因超时被销毁 + 只有全部定论时才回收 + 复用靠代次比对」这一组合，
   不是任何顺序假设。
7. **回收必须由注册表自己触发**。只挂在 `result()` 上是不够的：`uninit()` 的 `abandon_all()`
   路径、用完即弃的调用方都不会经过 `result()`。因此 `create()` 在槽位紧张时自愈式回收一次，
   `abandon_all()` 结束时也回收。放弃视同完成（结果已定 = 失败）并记完成序号，
   否则被放弃的条目会永久占槽。

8. **`complete()` 加锁的豁免与边界**：上文 2026-10-18 条目原写作「回调不允许加锁或分配」，
   该措辞已于本次修订为「避免分配与长时间临界区；数据面回调不加锁」。控制面回调是**事件型**
   （每条命令一次），`complete()` 只做「查表（注册表锁）+ 写 6 个字段（单条命令自己的锁）」，
   两把锁都在微秒级、不分配、不等待、不回调下游，且不持有任何锁跨线程通信；与数据面回调
   （每条包一次，10 Hz/台以上）不在一个量级。若后续把 `complete()` 接到会阻塞的下游逻辑，
   必须改为投递到队列由消费线程执行。
9. **`uninit()` 不做「等回调结束」的假设**。`LivoxLidarSdkUninit()` 不等待在途回调
   （`sdk_core/livox_lidar_sdk.cpp:110-124`），因此 `RealLivoxApi::uninit()` 先
   `abandon_all()` 让所有等待方**立即**得到失败（`kTimeout`，语义是「该命令永远不会再有应答」），
   再调用 `LivoxLidarSdkUninit()`；注册表随进程存活，绝不依赖「反初始化后不会再有回调」。
10. **错误码有符号保真**：`Response::status`/`vendor_code` 为 `int32`，SDK 的 -4/-9 不再回绕成
   4294967292 之类的值并落到 `Error::vendor_code`。

Alternatives:
- 保持 800 ms、只修悬垂：迟到通知仍会被下一条命令认领，「失败判成功」无法消除；
- 等待方持 `shared_ptr` 并改为条件变量等待：等待方返回后回调仍可能 `notify` 已销毁的条件变量，
  故 `State` 必须脱离等待方生存期；
- 注册表不回收、进程退出统一释放：最简单且正确，代价是常驻内存随超时命令数线性增长；当前
  取「按 token 顺序回收 64 条窗口」，窗口内等同于此方案；
- 用 SDK 的 `seq` 做匹配：SDK 未暴露该字段，不可用。

Consequence:
- 单条控制命令的最坏等待时间 800 ms → 1200 ms，`open()`/配置路径的最坏耗时相应增加 400 ms；
  仅在雷达不回话时触发。
- 新增 core 测试文件 `test/livox/control_await_test.cpp`（T1–T6 + 两条注册表契约用例），
  SDK 关闭时也执行。

## 2026-12-09 三层重构：Exchange / Hardware Adapted / Lower Driver（Issue #17）

Context: Issue #17 提出把本仓重构为 Exchange / Hardware Adapted / Lower Driver 三层。
`hal` 这个名字同时指「设备数据取流」和「厂商码翻译」两件事，且本仓没有交付层，
于是「把数据送到消费者手上」实际落在每个消费者各自订阅 ROS 话题上。
§七 的八个裁决问题中，1（分层本体）、3（包粒度）、4（多消费者立场 A｜各自持源）、
5（视觉端同进程）、7（去 ROS 化判据）、8（先 Exchange 后 Adapted）由 owner 与提案方先行定案；
本条目记录其最终落地形态，并重点留痕**第三条推翻了 2026-10-18 条的既有裁决**。

### 裁决一：分层本体采纳，层号不变

Decision:
- 采纳三层：Exchange / Hardware Adapted / Lower Driver；
- 「基底」独立成概念：`time/`、`FrameLease`、`FramePool`、`ImageFrame` /
  `PointCloudFrame` / `ImuSample` **不属于任何一层**，三层都可以依赖；
- `.diesel-layer` 保持不变（`layer: L1`、`depends_on_layers: [X2]`）——重构的是仓内分层，
  不是仓在算法结构中的层号；
- 契约文件：[docs/architecture_layers.md](docs/architecture_layers.md)，本条目是其裁决依据。

Reason:
- 问题不在 ROS，在「只有一个出口」；「数据怎么交付」本就该是一个端口
  （`foray_docs/algorithm_structure.md` §1.6 的 L2 上行中间件端口）；
- 基底独立是必须的：帧与租约既是 Adapted 的返回值、Exchange 的交付物，
  也是 Lower Driver 写帧后的终态，任何一「层」独占它都会制造反向依赖。

Alternatives:
- 只加一个 `DirectSource` 包、不动 `hal`：改名收益为零，但厂商码仍住在驱动里；
- 新开 `diesel_platform_base` 包承载基底：`find_package` 链多一跳，
  收益仅名字好看，与 2026-10-18 条否决 `diesel_platform_net` 独立成包同理由。

Rejected:
- 为了「层次整齐」把 `time/` 也搬进新命名空间——见裁决二。

### 裁决二（推翻 2026-10-18）：`hal` → `adapted`，`time` 不动

Decision:
- **推翻** 2026-10-18 条中「命名空间刻意不动（`diesel_platform::hal` 保持）」的裁决；
- 命名空间 `diesel::platform::hal` → **`diesel::platform::adapted`**；
- 头文件目录 `include/diesel/platform/hal/` → **`include/diesel/platform/adapted/`**；
- target `diesel_platform_hal` → **`diesel_platform_adapted`**，`EXPORT_NAME hal` → `adapted`，
  别名 `diesel_platform::hal` → `diesel_platform::adapted`；
- **不提供** `diesel::platform::hal` 短路别名（提供它就等于「没改」，两套名字会长期并存）；
- `time/` 目录、`diesel::platform::time` 命名空间**一律不动**；
- `link` 的 target / EXPORT_NAME / 命名空间**一律不动**，只改「层归属」的文档口径。

Reason:
- 2026-10-18 的「命名空间不动」是在「只是搬目录」的前提下成立的：收益是让下游不改链接。
  这一次 `hal` 的**语义**已经从「设备数据取流」扩成「Hardware Adapted（含厂商码翻译）」，
  名实不符本身就是要修的问题——留着 `hal` 等于让三层的名字里仍然只有一层是准的；
- 本次改名的**真实半径**已量清：两个驱动里 `hal::` 共 489 处，其中 488 处是裸限定
  `hal::X`（经 `namespace hal = diesel::platform::hal;` 或所在命名空间内可见性生效），
  仅 2 处是 `namespace hal = diesel::platform::hal;` 别名声明本身，
  **没有一处**写成 `diesel::platform::hal::` 全限定。驱动无需业务改动，只需改 include 路径与两处别名；
- core 包内 `platform::hal` 引用共 74 处，以目录改名 + 机械替换即可完成。

Alternatives:
- 保留命名空间、只改 target 名：改名半径最小，但两层语义仍混在一个名字下，
  下一个接入者还得先读文档才知道 `hal` 是「Adapted」；
- 同时提供 `hal` 与 `adapted` 两个命名空间做过渡期并行：过渡期无终点，等于永久保留两套名字。

Rejected:
- 用 `using namespace adapted;` 让旧代码无感：污染驱动可见性，且掩盖了本次改名的意图。

**Consequences（必须接受、必须偿还）**：
1. **两个已实机验证的驱动必须重新编译并复验**：Livox（Mid-360s，dev_type 35）与
   Hikvision（MV-CS004-10GC）的 HIL 结论在改名后**不再自动成立**，需重跑；
2. 下游（`diesel_localization`、`diesel_navigation` 等）凡链接 `diesel_platform::hal` 的，
   `target_link_libraries` 必须改为 `diesel_platform::adapted`——这是**破坏性接口变更**；
3. 2026-12-09 时点本机没有 MVS SDK 与 Livox SDK2，只能给出 stub/mock 全绿的证据；
   **真实 SDK 构建与 HIL 是一条必须在现场补的欠账**，不因「stub 全绿」而销账；
4. 若改名后必须回滚，代价 = 同样的机械替换再做一次 + 驱动再验一次。

### 裁决三：包粒度 = 单包双 target

Decision:
- 新增包 `src/diesel_platform_exchange`（`package.xml` name = 目录名，`build_type=cmake`）；
- 单包双 target：`diesel_platform_exchange_ipc`（纯 C++，恒存在）与
  `diesel_platform_exchange_ros`（仅 `-DDIESEL_PLATFORM_WITH_ROS=ON` 时存在）；
- `EXPORT_NAME` 分别为 `exchange_ipc` / `exchange_ros`，别名 `diesel_platform::exchange_ipc`
  / `diesel_platform::exchange_ros`；
- 头文件 `include/diesel/platform/exchange/`，命名空间 `diesel::platform::exchange`；
- ros target 用 `ament_target_dependencies(rclcpp sensor_msgs)`（或 `rclcpp::rclcpp` 形式）链接，
  **禁止**让裸库名进入导出文件。

Reason:
- 沿用 `core + hal` 合包的先例：两个通道共享同一套 Source 契约，分两包要先定义一个「接口包」，
  三包循环 `find_package` 比一个编译开关更贵；
- 「编译期开关按有多少 SDK/中间件，而非按包」是 Issue #17 §3.2 的硬需求。

Alternatives:
- `diesel_platform_exchange_ros` / `_ipc` 各自成包：本期 ROS target 只有发布路径，
  拆分换不来隔离收益，却多一次版本协调。

### 裁决四：多消费者立场 = A｜各自持源

Decision:
- 选 A：每个消费者各自持 `Source`，端口层**不扇出**；同一 `Device` 构造第二个 `Source`
  必须显式失败（`ErrorCode::kInvalidArgument`），不得静默产生数据竞争；
- 扇出（B）留接口位，需单独立项设计 `FramePool` 并发模型。

Reason: §4.1 已冻结 `FramePool` 单写单读 + 最新帧邮箱，扇出等于推翻这条既有契约；
视觉端第一需求是「同进程、不依赖 ROS」，不是「多消费者共享一帧」。

### 裁决五：进程模型 = 进程内直通

Decision: `exchange_ipc` 第一版只做**进程内直通**（`FrameLease` 一手交一手）；
跨进程 shm / iceoryx 本期不做（Issue #17 §六）。**零拷贝只是 `exchange_ipc` 的能力**，
不是 Exchange 层的能力——`exchange_ros` 必有一次深拷贝，任何「Exchange 零拷贝」的表述都错。

### 裁决六：「去 ROS 化能力」的判据

Decision: 判据是「**算法包能否脱 ROS 构建并单测**」，不是「系统可否整体不跑 ROS」。
`diesel_navigation` 依赖 Nav2 / BehaviorTree.CPP，「系统不跑 ROS」在该侧事实上不成立。

### 裁决七：落地顺序 = 先 Exchange 后 Adapted

Decision: 先落 `exchange_ipc` 直通 + Fake 设备测试（验收 1/2/4/5），再上移 `link` 口径与
错误码翻译（验收 6）；两条线**可并行**，Adapted 线内部必须串行 `hal/` → `link/` → 错误码。

Reason: 反过来做会让驱动在两个版本间反复改。

Reason（本条整体）:
- 分层契约只有在实现者看到同一份冻结文本时才不漂；把裁决、命名、错误归属、验收证据
  四项一次写死，比派出去后每轮回来问一次便宜；
- 改名与包拆分都是**不可逆的对外面**，必须在动手前把代价写清，而不是动手后发现。

Alternatives（本条整体）:
- 先实现再补文档：与 AGENTS.md「每完成一个逻辑单元同步更新 tree.md / decision.md」相反；
- 让实现者各自决定命名：两个驱动的 include 路径会分叉。

Rejected（本条整体）:
- 本期就做跨进程 shm：需要重设计 `FramePool` 并发模型，与「视觉端第一条需求」无关；
- 在 Adapted 内引入 `rclcpp` 换取「统一交付」：直接推翻 2026-10-18 的核心结论。

### 已确认遗留（本条目）

- `exchange_ros` 的消息类型映射（`Image` / `Image` 编码名 / `PointCloud2` 的 `fields` 布局 /
  `Imu` 协方差）尚未冻结，本期只冻结 `header.stamp` 与 `sync` 的对照关系；
- Livox SDK 回调返回码（区别于包解析错误）本轮未上移，仍由驱动转发；
- 「设备无关的字节流/帧读写接口」本期没有新增独立接口文件，接口位由 `link` 的目标形态体现；
- 两个驱动的真实 SDK 构建 + HIL 必须在现场复跑（见裁决二 Consequences 第 3 条）。

---

## 2026-12-09 三层重构落地实录：提交归属、并发事故与两处人工判断失误

Context: 三层重构的**实现阶段**（非契约阶段）在 `refactor/three-layer-architecture`
分支上由六个并行实现者完成。过程中出现三次写入冲突、一次提交被抢、一次文件被并发覆盖，
以及队长本人的两次判断失误。本条记录这些事实，使后来人看 `git log` 时不会把
旧团队的成果误记作本轮的产出，也不会把已被证伪的解释当成结论。

### 留痕一：`568be7f` 是旧团队成果，不是本轮产出

Decision: `568be7f refactor(layering): hal 包更名为 adapted 包`（62 files changed,
+680/−679）由**本项目重构之前的既有工作**产生，不是本轮任何任务线的产物。

Reason（须留痕的事实）:
- 该提交一次性把 core 改名与两个驱动的全部 `include` / 命名空间搬完，横跨三个包；
- 与 AGENTS.md「按逻辑单元小步提交」相反，但**已成事实、不回改历史**（改写公共分支
  历史在本仓属破坏性操作），故记录归属而不重写；
- 本轮 `t2`（Core 改名）、`t3`（Livox 对齐）、`t4`（Hikvision 对齐）三条任务线在接触
  代码时，改名主体已经存在，成员报告的「完成」多为**接手并核实**，非新增产出。

Consequences:
- `git log --author` 无法区分本轮与旧团队（同一 `user.name`），归属只能靠本条留痕；
- 评审该提交时，应把它当作「一个已合并的大改名」，而不是本轮的一次小步提交。

### 留痕二：`69cf39e` / `9f63b38` 的拆分是被并发提交打断的结果

Decision: 厂商码上移原本是单一逻辑单元，实际落成 `69cf39e` + `9f63b38` + `5e612a3`
三个提交，**不是设计如此**，而是工作副本在未提交期间被另一个实现者提交（`49f0e82`、
`69cf39e`）后只能落成增量的结果。

Reason: 六个实现者共享同一工作区与同一分支，路径级「写域互斥」只是约定、不是锁。
`src/diesel_platform_driver_livox/src/livox/packet_parser.*`、
`src/diesel_platform_core/include/diesel/platform/adapted/mvs_error.hpp` 同时落在两条线的
写域里。

Consequences:
- 本次之后，并行实现**必须一人一个 git worktree**；共享工作区的并行方式在本仓被禁止；
- 审查这三个提交时，应按「一个逻辑单元的碎片」合并理解，不要按单提交语义解读。

### 留痕三：`ros_time_test.cpp` 曾被并发覆盖后找回

Decision: `src/diesel_platform_exchange/test/ros_time_test.cpp` 在并行期间被另一变体
编辑，`exchange-dev` 以自己的旧副本**未先读文件即覆盖**（不安全写）；事后从该变体
留存的副本找回原文，最终内容无丢失，`4d85c66` 中的版本是双方意图的合成版。

Reason: 与留痕二同根——共享工作区。覆盖前不读文件是操作错误，但实施者主动交代了
事故与找回过程，故记录事实而非追责。

Consequences:
- 该文件当前的对照测试同时验证「ipc 与 ros 两条通道绑定的设备是同一台」，由
  `RosTimeTest.BindingIsSharedWithIpc` 覆盖；测试可执行文件同时链接两个库，
  两库之间无依赖。

### 留痕四：队长两次判断失误（本仓惯例：错误同样入档）

Decision: 本轮队长（Lead）有两次判断失误，均已在协作对话中更正，此处留档以免
后来人拿错误结论当依据。

1. **「`build_all.sh` 把 exchange 测试混入 core 计数」——错误。**
   查 `core-ctest.log` 后确认 321 条全部是 core 自身用例（`ConfigResolverTest` 27、
   `ConfigBinderTest` 21、`SetupTest` 16、`RoboLinkCodec` 16、`NetlinkWireTest` 16 等），
   无一条 exchange 测试混入。当时的「321 = 308 + 13」算式吻合是巧合，不是因果。
2. **同一错误被重复一次。** 成员报告「那 13 条是 `exchange_ros` 测试」后，
   队长一度采纳该解释；该解释同样错误（13 条实为 `69cf39e` 的映射单测）。
   双方均在同一个方向犯错：**看到算式吻合就当成因果**。

Reason（入档理由）: 与「破坏性接口变更留痕」同理——一个被证伪的归因若只存在于对话里，
后来人仍会从 `git log` 与旧日志里重新推出同样的错误结论。

Consequences:
- 本轮验收基线以**队长亲手在干净目录跑出的数字**为准：core 324（2 skipped）/
  livox 59 / hikvision 108，`/opt/ros` 在 ctest 日志中出现 0 次；
- 成员报告的计数一律视为线索，须由队长复跑确认后才进入 `plan.md`。

### 留痕五：`header.stamp` 的实现语义（补充裁决，细化 2026-12-09 条 §8）

Decision: `exchange_ros` 写 `header.stamp` 时，**只有** `TimestampSync::kPtp` 与
`TimestampSync::kGpsPps` 做绝对时间换算；`kUnknown` / `kNoSync` / `kHostReceive` /
`kDeviceCalibrated` / `kPps` 一律写 `0`，并记录一次 debug 日志。

Reason: 2026-12-09 条 §8 第 1 行（`rclcpp::Time(stamp.ns, RCL_SYSTEM_TIME)`）与第 4 行
（「无同步帧 stamp 为零」）若对所有帧生效则自相矛盾——设备时间单调但不绝对，
按 Unix 纪元解释会跳到未来或过去。本条按第 4 行的意图收紧第 1 行的适用范围。

Alternatives:
- `kPps` 也按绝对处理：`kPps` 只提供秒级脉冲沿，无法给出绝对时刻，反而更糟。

Rejected:
- 对无同步帧取 `now()` 填充：伪造时间，且与 §8「不取 now()」直接冲突。

### 2026-12-10 追记：P1 像素格式编码错标，改为拒绝发布

评审 `hxsdds` 在 PR #18 报告：YUV422 帧经 ros 通道发布时 `encoding` 标为 `mono8`，
载荷却是 2 字节/像素。本轮实测复现并修复。

**复现**（Fake 8×8 YUV422 帧，`stride=16`）：`to_image_msg` 产出
`encoding="mono8"`、`step=16`、`data.size()=64`。订阅端按 `mono8` 推算应得
`8×8×1=64` 且步长 8，实际步长是 16——每行错位一倍，画面立刻花掉。

**为什么不能保留 `mono8` 退化**：`sensor_msgs/Image` 只承载编码名和原始字节，
订阅端完全依赖编码名反推每像素字节数。标错编码不会报错、不会有告警，订阅端只会
看到花屏，无从判断是数据坏了还是相机坏了。原本注释的理由是「这些格式驱动写入设备
前就会返回 kUnsupportedFormat」——核实后该理由对 10/12 位 Bayer 成立，对 YUV422
不成立（Fake 设备与后续驱动都可能产出 YUV422），且即使成立也不构成理由：驱动侧
拒绝不等于通道侧可以对不可能出现的数据撒谎。

**Decision**：无对应 `sensor_msgs` encoding 的格式（`kBayerRG10` / `kBayerRG12` /
`kYuv422`）改为**拒绝发布**：

- `RosSource::read()` 检测到无映射直接返回 `ErrorCode::kUnsupportedFormat`，
  消息串带格式名，不调用 `publish_frame`；
- `to_image_msg()` 对这几种格式返回**空消息**（`encoding` 与 `data` 皆空），
  作为独立调用时的确定性行为，不再是「发一帧标错的消息」；
- `encoding_of()` 的注释改为说明「空串的唯一合法处理是拒绝」，删掉退化措辞。

**Alternatives 与取舍**：

| 方案 | 取舍 |
|---|---|
| 继续 `mono8`（现状） | 否决：静默损坏，无任何信号 |
| 转成 `yuv422` 以外的编码再发（CPU 转换） | 否决：实时路径做像素格式转换会引入每帧 CPU 开销与延迟，超出通道职责；需要转换的调用方应在接入前自行处理 |
| 发空 `data` 但保留原编码 | 否决：订阅端仍会按不存在的 payload 解读，问题从花屏变成空帧，同样静默 |
| **拒绝发布 + 明确错误码** | **采用**：调用方拿到 `kUnsupportedFormat` 和格式名，能在接入阶段发现 |

**Consequences**：

- ros 通道与 ipc 通道在这里**行为不同**（ipc 透传原始载荷、不附编码名，不存在标错
  的可能；ros 消息强制携带编码名）。已写进 `RosSource::read()` 的 Docstring，避免
  使用者以为两个通道等价而只测了 ipc；
- 拒绝发生在**发布前**，`out` 已持有租约，调用方按帧池规则释放即可；
- 日后若要支持 YUV422，应补正确的 `encoding` 映射（`sensor_msgs` 有 `yuv422` 家族）
  并同步更新本表与 `architecture_layers.md` §6.1；
- 新增 5 条用例（拒绝 YUV422 / 拒绝 10-12 位 Bayer / `to_image_msg` 不返回假 mono8 /
  7 种支持格式逐条映射 / RGB8-BGR8 正确），两个变异（删拦截、恢复 mono8 退化）
  均被用例拦下。

### 已知局限（本条）

- `src/diesel_platform_exchange/src/binding.cpp` 由 `exchange_ipc` 与 `exchange_ros`
  **各自编译一份**，两库之间无依赖（下游可只装一个通道）。代价：同一进程同时链接
  两库时存在两张绑定表，「一 Device 一 Source」的约束在跨通道时失效。发布 1.0 前
  若出现「一个进程要同时用两个通道」的需求，应把绑定表提出为第三个 target 或让
  ros 依赖 ipc，届时需改契约 §4 与 §7；
- `exchange_ros` 的消息类型映射（`Image` 编码名 / `PointCloud2` `fields` / `Imu` 协方差）
  只做了最小实现：`Mono10/12` 归 `mono16`，32 位 Bayer 编码位序按
  `sensor_msgs/image_encodings.hpp` 注释映射（RGGB，非 Bayer 记法；原文如此，实现者已按头文件
  注释取证）。以上均**未冻结**；
  > 2026-12-10 更新：10/12 位 Bayer 与 `YUV422` 的 `mono8` 退化已废除，改为拒绝发布，
  > 见下方「2026-12-10 追记：P1 像素格式编码错标」；
- `.gitignore` 本轮追加了 `.dsh-tmp/`（本地构建/安装/日志目录），属构建产物约定，
  与 DSH 本地工具链绑定，换工具链时应复核。

## 2026-12-09 三层重构收尾：验收签收、欠账与过程纠错

Date: 2026-12-09

Context: 前述「三层重构：Exchange / Hardware Adapted / Lower Driver」的七条裁决已落地，
Issue #17 §五 六条验收由独立第三方（只读实现者的构建产物、自建构建目录）逐条核验。
本条记录**验收结论、地板演进、未销账的欠账**，以及本轮**过程层面**的三次误判——
后者不是流水账，每一条都改写了一条流程规则。

### 验收结论：Issue #17 §五 六条全部 pass

> **2026-12-14 复核**：上面这句是 2026-12-09 签收当时的结论口径，此后计数批次改动把 #5/#6
> 重新打开——`plan.md`「三层重构验收」表明示为**四条已勾、#5/#6 未勾**（#6 依赖驱动侧改名
> 收尾）。验收状态一律以该表为准；本节正文保留原文作为历史记录，不作改写。

| # | 判据 | 结论 | 关键证据 |
|---|---|---|---|
| 1 | 脱 ROS 构建 | pass | 四包在 `bwrap --dev-bind / / --tmpfs /opt/ros` 下全绿；四份 ctest 日志 `/opt/ros` 各 0 次 |
| 2 | 出口等价性 | pass | 模板帧逐字段 + 载荷逐字节；另有用例断言 `lease->data` 与直调 `read()` 同址 |
| 3 | 时间语义不漂移 | pass | `exchange` 内零本地 `TimeInfo`；§6.3 四行映射逐值核对；ros 侧 `header.stamp` 与 `stamp_is_absolute_epoch` 自洽对 7 种 `sync` 全覆盖 |
| 4 | 单消费者契约 | pass | 第二个 `Source` 返 `kInvalidArgument` + message 含 `device already bound`；析构后可重新绑定 |
| 5 | 可插拔可测 | pass | 核验方自建非 SDK 的 `FakeByteChannelCamera` 接入 `make_source` 成功 |
| 6 | 不回归 | pass | 333 / 21 / 59 / 108 均不低于地板；`.diesel-layer` 自契约起未变；`rclcpp` 在 Adapted 与两个驱动零命中 |

基线地板（只升不降）：core **333**（331 通过 / 2 自检 skip）· exchange **21** ·
livox **59** · hikvision **108**。演进路径 308 → 324/11 → 333/21 见
`docs/architecture_layers.md` §10。

> **2026-12-10 追记**：上表是 12-09 签收当时的事实，此后审计批次改了计数，**地板已移为
> core 332 / exchange 25 / livox 59 / hikvision 108**（`f354410` 删掉零调用的
> `PacketKindClassification` 用例 −1，`959bb15` 新增解释绑与异常安全用例 +4）。core 从 333
> 降到 332 是**主动删除死代码用例**所致，不是回归；`docs/architecture_layers.md` §10 的演进表
> 已补该行。本节上表的数字保留原样作为历史记录，不再代表当前地板。

### 验收 #1 的验证方法被改写：`env -u` 不够

初版契约写的是「在 `env -u ROS_*` 的 shell 里跑」。核验方指出：**剥离环境变量不等于
机器上没有 ROS**——本机确有 `/opt/ros/humble`，仅 unset 变量时任何硬编码路径的
`dlopen`/`find_package` 仍可能命中。改用文件系统层面遮蔽
（`bwrap --dev-bind / / --tmpfs /opt/ros`，进程视角 `/opt/ros` 为空目录）后仍全绿，
才构成「脱 ROS 构建」的证据。

Consequences: 结论表述必须同时写明「本机确有 `/opt/ros/humble`，此处只证明剥离后
全绿且无泄漏」，**不得简写成「机器没装 ROS」**。此法已写入契约 §10。

### 未被这条验收覆盖的欠账（不得因「六条全绿」而销账）

1. **真实 SDK 构建与 HIL 未复跑**。本机无 MVS SDK（`/opt/MVS` 不存在）、无 Livox SDK2，
   两驱动只给出 stub/mock 全绿的证据。`hal` → `adapted` 是**破坏性改名**，
   两个已实机验证过的驱动必须重新编译并复验——这是裁决二 Consequences 第 3 条，
   仍为**现场欠账**。
2. **三个 MVS 码未收录**：`kNullPointer` / `kImageNotComplete` / `kImagePartMissing`。
   本机无 SDK、历史无引用、外部错误码表亦无此三名，故**不收录、不臆造**，
   真返回时走 `map_mvs_error` 默认分支 → `kSdkError`，`vendor_code` 仍按位保真
   （见 `adapted/mvs_error.hpp` 头注释）。拿到确凿数值再补。
3. **`exchange_ros` 消息类型映射仅最小实现且未冻结**：见上一条目的已确认遗留。
4. **`src/binding.cpp` 被 `exchange_ipc` 与 `exchange_ros` 各自编译一份**：
   同进程同时链接两个通道时会出现两张绑定表，「一 Device 一 Source」跨通道失效。
   契约 §4 已注明届时须提为独立 target 或让 ros 依赖 ipc。
5. **`clang-format` 本机 23.1.5 与 CI 钉的 18.1.8 不一致**，格式检查无法本地复现。

### CI 中的一个真空洞（已补）

`build-ros2` 作业 `colcon build` 未传 `-DDIESEL_PLATFORM_WITH_ROS=ON`，而 exchange 包的
`ros` target 默认 `OFF`。结果是：**唯一有 ROS 环境的作业不编 ROS 代码，
而编 ROS 代码的地方没有 ROS**——`ros_source.cpp` 与全部 `RosTimeTest` 在 CI 上零覆盖。
已补 `ci.yml` 的 `build-ros2`（`01c29ed`）。`build-cmake` 的显式 `OFF` 保留不动，
它是防 `rclcpp` 渗进无 ROS 作业的闸门，两处**不可互相「对齐」**。

### 过程纠错三条（每条都改制了一条流程规则）

**其一：核对「孤岛提交」必须看 diff，不能只看 `git log`。**
接手时见到 `f40e13a` 挂在 `eba18ef` 上，即判定为「已完成的 t4 待合入」，并据此派了
一整个合入任务。实测 `git diff --stat eba18ef f40e13a` = **0 文件 0 行**——它是空提交
（前一任实现者因 REPL 层行过滤污染测量脚本，误用 `--allow-empty` 产生）。
且主线相对它**领先** 14 文件 +102/−184，硬合会把厂商码上移回退。
Rule: 判定一个提交「已含哪些改动」只能以 `git diff`/`git show` 为准，
`git log --oneline` 只回答「有没有这个提交」，不回答「它有没有内容」。
空壳分支（`refactor-hikvision-align`）与仅作指针的分支（`merge/t4`）已清理，
删前均验证过「无独有提交」。

**其二：grep 计数不能当作「改动是否干净」的判据。**
验收 t12 时把 `grep -rn 'MV_E_' <驱动>` 的期望值设为 0，实际为 2 判 fail；
复核后发现两处都是**注释里的业务举例**（「单次 `MV_E_ABNORMAL_IMAGE` 之类的偶发错误」
「裸写 0 会被 MVS 判成 `MV_E_GC_RANGE`」），删掉才是损失。
Rule: 以计数值设 gate 时，必须同时约定**哪些命中是允许的**；否则 gate 会逼实现者
删掉本该保留的注释。

**其三：地基类型必须唯一定义，不能「冻结在调用方」。**
契约 §6.3 初稿把 `struct TimeInfo` 冻结在 `namespace exchange`，而实现侧合理地把它
作为**基底概念**放在 `adapted`——两者一冲突，`exchange` 内就会出现与 `adapted` 同名
不同物的第二个 struct，`exchange_ros` 内部原本就有一个本地版
（`ros.hpp:33-40`，字段是 `time::Timestamp` 而非 §6.3 的 `TimeDomain`）。
最终冻结为：`TimeInfo` / `TimeDomain` / `make_time_info` **唯一定义于 `adapted`**，
`exchange` 只能引用，禁止另立 struct、禁止 `using` 别名伪装成包内类型。
Rule: 一个类型若描述的是**驱动产出的帧**，它属于基底，不属于任何一条通道；
把它冻结在通道里，等于要求每条通道各复制一份——正是本轮要消灭的重复。

### 本轮有效但此前未成文的做法

- **一人一 worktree**：此前并行时发生过「甲未提交、乙抢先提交、丙被迫落成增量」
  （`69cf39e`/`9f63b38`/`5e612a3` 三个碎片提交即此事故的产物）。本轮改为每个实现者
  从最新主线切独立 worktree、单提交、cherry-pick 回主线，未再发生归属争议。
- **基线由队长亲跑**：地板数字不采信成员报告，队长在干净目录用同一脚本复跑，
  且**只认用例名不认 CTest 序号**（序号会随用例增删漂移，实测已从 #306/#311 漂到 #315/#320）。
- **查不到就说查不到**：三个 MVS 码的证据链（本机无 SDK、全历史无引用、
  外部表无此三名）写进头注释而非填一个「大概对」的数值。


## 2026-12-10 PR #18 审计修复：RosSource 析构不解绑、改名残留与文档口径

Date: 2026-12-10

Context: PR #18（review 6274056446）对三层重构的审计给出 P0/P1/P2 三档问题。
本条只留痕本轮**改了什么、为什么这么改**，逐条问题的原始描述见 PR 审计正文。
适用分支 `refactor/three-layer-architecture`（基线 `76b9aec` 之上追加提交）。

### P0-1：`RosSource` 析构不解绑 → 解绑守卫提升到 exchange 内部公共头

Decision:
- 绑定/解绑守卫从 `src/*.cpp` 的「派生的 `make_*` 里顺手解绑」提升为**可复用的 RAII 守卫
  `detail::BindingGuard`**，实现落在 exchange 包的内部公共头
  `include/diesel/platform/exchange/binding.hpp`，`exchange_ipc` 与 `exchange_ros` 共用同一份实现；
- 两个通道的实现对象（`ipc.cpp` 的 `IpcSource`、`ros.hpp` 的 `RosSource`）各持一个**成员**守卫，
  声明在所有被解绑对象之后 → 析构最先 → `RosSource` 的析构内完成解绑，发布者与设备引用在其之后释放；
- 守卫**构造不碰绑定表**，只有 `bind()` 成功的对象才在析构时解绑：构造因此永不失败，
  也不会误删别的 `Source` 的条目；解绑时守卫仍持设备强引用，`~Device` 不会发生在绑定表互斥锁内。

Reason:
- 契约 §6.1「第一个 `Source` 析构后解绑、同一 `Device` 可再次构造」此前只在 ipc 成立：
  ros 通道的析构没有走解绑，`RosSource` 死后设备仍留在绑定表里，`make_ros_source()` /
  `make_source()` 对该设备此后一律返回 `device already bound`——这是一次**泄漏式**契约违背，
  而不是「少一条用例」；
- 解绑做成「持有即负责」的成员守卫，是让「新通道实现者忘了写解绑」在结构上不可能发生——
  守卫是成员的必然一部分；放在 `make_*` 的尾部调一次就只能靠每个实现者记得，同一个坑会再踩第三次。

Alternatives:
- 仅为 `RosSource` 补一次 `detail::unbind_device()`：改动最小，但把守卫重新交给派生类，
  下一个通道（如 `exchange_shm`）仍需人肉记得；
- 用 `shared_ptr` 自定义 deleter 做绑定/解绑：绑定落在创建期、解绑落在最后一个引用消失时，
  与「Source 析构即解绑」的冻结语义不一致（`Source` 已销毁但调用方仍持 `device` 引用时不解绑）；
- 把绑定/解绑放进模板基类 `Source` 的构造/析构：`Source` 是纯契约模板，`make_*` 失败时的回滚
  与返回值语义都要额外绕路，且模板基类多一个成员会泄漏进每个实例的布局。

Rejected:
- 把 `bind_device()` 改成在 `Source` 构造后再调用的显式两步 API：中间态存在「构造成功但未绑定」，
  违反「同一 `Device` 上的第二个 `Source` 必须失败」。

Consequences:
- 契约文档 §6.1 新增一行「解绑守卫的归属」，并改写「第一个 `Source` 析构后」那行为**必须**；
- 现有「第二个 Source 失败」用例不变；ros 侧新增「析构后可再次绑定」的用例，
  测试目标名 `ros_time_test.cpp` 下的 `RosTimeTest` 套件。

### 绑定表语义：默认链接只有一张表，符号隔离才会分裂

Decision:
- 同一进程里，两个 **STATIC** 库（`exchange_ipc` 与 `exchange_ros`）同时被链接时，
  链接器对同名符号（`binding.cpp` 里的绑定表与 `detail::bind_device()` /
  `unbind_device()`）**去重**，最终只有**一张**绑定表，「一 Device 一 Source」在进程内成立；
- 两个 `.so` 各带一份 `binding.o`、按默认链接方式加载时，注册表仍是同一个外部符号，
  **同样只有一张表**（2026-12-10 审计修复期间以 SHARED 组合实测：ipc 侧绑定后
  ros 侧重绑仍被拒，跨 `.so` 共用表用例通过）；
- 只有对注册表做符号隔离——`-Bsymbolic`、`--exclude-libs`、或给注册表加 hidden
  可见性——才会分裂成两张表；这类组合本仓**未构造、未实测**，不做断言；
- `CMakeLists.txt` / `binding.cpp` / `ipc.cpp` 的注释一律以上述实测结论为准。

Reason:
- 2026-12-09 条「未被这条验收覆盖的欠债」第 4 条把 `src/binding.cpp` 被两个 target 各编一份
  当成「跨通道绑定失效」的常态，依据是「两份 `.o` → 两张表」的直觉；静态链接的符号去重
  让这个直觉不成立（以 `RosTimeTest.BindingIsSharedWithIpc` 的实际行为复核）。
- 审计修复期间一度把「跨 DSO 才是两张表」当成例外结论写进注释，2026-12-10 以 SHARED
  组合实测把它也推翻了：`.so` 里对同一外部符号的引用仍解析到同一份定义。故本轮再更正一次，
  只保留「默认链接单表」这一条实测结论，分裂条件改为未实测的假设并注明。
- `binding.cpp` 仍编进两个 target 而不是让 ros 依赖 ipc，理由是「只要 ros 时不该被拉入 ipc」，
  这条理由**不受**上面的更正影响，故保持不变。

Consequences:
- 「一 Device 一 Source」依赖链接器的符号解析行为，**没有编译期保证**；
- 若将来某个通道改为插件式加载并对符号做了隔离，必须重新评估——届时宜把绑定表提为
  独立 target，而不是靠链接器巧合。

### 解绑守卫的成员位置与「安全来自哪里」

> **2026-12-10 追记**：本节的「锁内析构安全来自 `release()` 两步次序」已被下方
> 「2026-12-10 追记：P2-4 绑定表条目改为锁外析构」取代——安全性现在由
> `unbind_device()` 接口本身保证。本节保留为决策留痕；其**顺序契约**
> （`binding_` 必须声明在需解绑释放的强引用成员之后）仍然有效，理由已收窄为
> 「解绑时设备必须存活」，不再是「防止 `~Device` 落进锁内」。

Decision:
- `detail::BindingGuard` 的成员声明位置仍统一放在所有需被解绑释放的强引用成员**之后**
  （`ipc.cpp` 为 `device_ → name_ → sync_ → binding_`，`ros.hpp` 同理），注释与真实顺序一致；
- 但「先解绑、后放强引用」的正确性**不依赖**声明顺序，而来自 `release()` 的两步次序：
  先 `unbind_device(key_)`、再 `keep_alive_.reset()`。解绑时守卫自己那份强引用仍在，
  注册表 `erase` 销毁的 `keep_alive` 永远不是最后一份，`~Device` 不会落进绑定表互斥锁。

Reason:
- 变异实验（把 `binding_` 挪回私有段第一行并同步构造函数）显示安全性确实不随顺序变化；
  但同一实验也暴露了顺序错误的真实后果——`-Wreorder` 警告 + 整包运行时 24 条用例 SEGFAULT
  （`IpcPassthroughTest.*` 与部分 `SourceContractTest.*`），因为设备强引用先释放后守卫再去解绑；
- 现有 `SourceContractTest.UnbindCompletesBeforeDeviceDestruction` 等用例**不能**充当顺序回归守卫
  （挪回第一行后单独跑仍 Passed），所以用例注释与 `binding.hpp` 类注释都写明了这一点，
  避免日后有人以为「测试绿了就等于顺序随便放」。

Consequences:
- 后续通道实现者若新增需要解绑释放的强引用成员，`binding_` 必须声明在其后；
  ~~想真正守住这条顺序，需要一个能观测 `~Device` 与互斥锁持有时序关系的探针，当前未做，
  留作已知测试缺口~~——**该缺口已补**，见下方 P2-4 追记的
  `SourceContractTest.DirectUnbindDestroysDeviceOutsideBindingMutex`。

### 2026-12-10 追记：P2-4 绑定表条目改为锁外析构

Decision:
- `BindingRegistry::unbind()` 不再在 `mutex_` 持锁期间销毁条目：锁内把条目
  **移入** `std::optional<Binding>`（`removed.emplace(std::move(it->second))`），
  只做 `std::string` / `std::shared_ptr` 的 `noexcept` 移动，再 `entries_.erase(it)`；
  锁释放后 `removed` 析构，若它是设备最后一份强引用，`~Device` 也在锁外执行；
- **不改成递归锁**：递归锁只是让重入不崩，`~Device`（join 取流线程、关 SDK 句柄）
  仍会在全局锁临界区内跑，阻塞面没变；
- 未改任何 API 签名：`unbind_device()` / `bind_device()` / `is_device_bound()` /
  `BindingGuard` 对外形态保持原样；
- `binding.hpp`、`ipc.cpp:26-32`、`ipc.cpp` 成员注释、`ros.hpp` 析构与成员注释
  同步改写：锁外析构是**接口自带保证**，顺序契约的理由收窄为「解绑时设备必须存活」。

Reason:
- 原实现 `std::lock_guard` 覆盖整个 `unbind()`，`entries_.erase()` 销毁 `Binding`
  （内含 `keep_alive: std::shared_ptr<const void>`）。若是最后一份强引用，`~Device`
  就在 `mutex_` 持锁期间执行；另一线程此时调 `bind()` 会死锁，即使不死锁也把阻塞
  回收放进了全局锁临界区；
- 正常路径（`BindingGuard::release()` 先 `unbind_device()` 后 `keep_alive_.reset()`）
  确实不会触发，**但注释挡不住误用**：`unbind_device()` 是 `source.hpp` 的公开函数，
  调用方直接用它就没有守卫垫着，锁内析构立刻可达。修在接口上而非文档上。

Consequences:
- 新增用例 `SourceContractTest.DirectUnbindDestroysDeviceOutsideBindingMutex`：
  不经守卫直接 `unbind_device()` 使条目成为最后强引用，另一线程以原子握手在
  `~Device` 期间调 `bind_device()`，析构里设 10 s 上限等 bind 完成并断言。
  **修复前必失败**（`saw_bind_finish` Actual:false，10 s 后断言失败而非挂死），
  修复后 1 ms 通过，`--gtest_repeat=200` 无抖动。变异核验由独立验证者复现：
  改回 `lock_guard` 覆盖 `erase` → `***Failed 10.00s`，还原后 diff 与交付态一致；
- 用例数：`WITH_ROS=ON` 45 → **47**；无 ROS exchange 25 → **27**；
- 残留风险：10 s 仅是失败路径预算（`ctest -j24` 留调度余量），不是产品参数；
  未跑 TSan/ASan，并发正确性证据来自该用例的时序断言而非竞态检测器。

### IMU：`Source` 的帧类型收窄到 `ImageFrame` / `PointCloudFrame`

Decision:
- `Source<FrameT>` 可用 `adapted::make_source()` 构造的类型收窄为 `adapted::ImageFrame` 与
  `adapted::PointCloudFrame`；IMU 仍走 `Lidar::read_imu()`，**不提供** IMU 工厂。

Reason:
- 契约与实践里 IMU 从未有对应工厂实现，`static_assert` 却放行 `ImuSample`，
  等于对外承诺了一个不存在的入口；收窄后编译期错误与文档一致。
- `ImuSample` 本身仍是 Adapted 的数据类型（`adapted/frame.hpp`），只是不经 Exchange 的 `Source` 交付。

Consequences:
- `Source` 模板的 `static_assert` 提示文案同步收窄；将来若要开 IMU 通道，须先补工厂与契约，
  不得靠放宽 `static_assert` 先放行。

### `package.xml` 的 rosdep `condition`：只对环境变量求值

Decision:
- `src/diesel_platform_exchange/package.xml` 里 `ament_cmake` / `rclcpp` / `sensor_msgs` 三条
  依赖改为**无条件 `<depend>`，不再写 `condition`**；原 `$DIESEL_PLATFORM_WITH_ROS == 'ON'`
  这类 CMake 选项引用恒为假，删除而不是改写；
- 「是否构建 ros target」的唯一开关仍是 CMake 的 `-DDIESEL_PLATFORM_WITH_ROS=ON`，
  `package.xml` 不再假装能表达它。

Reason:
- rosdep 的 `condition` 只对环境变量求值，看不见 CMake cache 变量；
  `$DIESEL_PLATFORM_WITH_ROS` 从未被导出为环境变量，条件因此恒假——rosdep 从不安装
  `rclcpp` / `sensor_msgs`，而构建期一旦开 `WITH_ROS=ON` 就需要它们。
  这是「写了条件但条件不起作用」的静默错误，比没有条件更难发现。
- 曾考虑「用环境变量给这三条依赖加条件」，最终**未采用**：那等于要求使用者先手工导出一个
  仅为本仓服务的新环境变量，rosdep 才能装对包，多一层隐式前置条件；相比之下无条件依赖
  只多装三个包、不需要任何额外环境约定。

Consequences:
- 依赖声明与 CMake 开关解耦，代价是**粗粒度**：任何在 ROS 2 环境里对本包跑 rosdep 的使用方
  （哪怕只想用纯 C++ 部分）都会被要求安装 `ament_cmake` / `rclcpp` / `sensor_msgs`；
- 是否**编译** ros 通道仍只由 CMake 的 `-DDIESEL_PLATFORM_WITH_ROS` 控制：默认 OFF 时
  CMakeLists.txt 完全不 `find_package` 这三个包，「装了但不用」不影响纯 C++ 构建。

### 提交规范缺口：scope 词表与代码目录几乎零交集

Decision:
- **本仓不跨仓修改** `foray_docs`，词表增补待组织侧评审；
- 本轮及此前的 39 个提交**不改写历史**（理由见 Reason 第 3 条），改为**前向合规**：
  本次修复之后的提交一律按下列规则书写；
- 在词表 PR 合入前，提交正文加一行 `Refs: <词表 PR 链接>`。

Reason:
- 实测口径（`git log --format='%s' origin/dev..HEAD`，39 个提交）：38 个带 scope、1 个无 scope，
  **0 个**落在 `foray_docs/repository_structure.md` §6.6 现行词表
  （`time math param log hal chassis gimbal shooter serial can`）内；
- 词表**实证过时**，不是提交写错：词表里的 `hal` 正是本分支 `568be7f` 全量改名为
  `adapted` 的那一层（HEAD 已无 `hal` 残留）；`math` / `log` / `chassis` / `gimbal` /
  `shooter` / `serial` / `can` 七项在本仓 `git log --all` 为 0 提交、从未有过对应目录；
  反向 `result` / `container` / `config` / `net` / `link` / `exchange` / `adapted`
  都是现存模块却不在表内。词表 blame 到 2026-11-12（`9c3484db`），早于 12 月模块定型；
- **不改写历史**：`AGENTS.md` 禁止「非必要 `rebase`」；分支已推送，PR #18 的 3 位评审
  正以 `862c44c` 为评审锚点，force-push 会使其失效。代价是这 39 个提交保持不合规，
  PR 中如实说明，不粉饰。

Consequences:
- 建议 `foray_docs/repository_structure.md` §6.6 的 `diesel_platform` 行替换为：
  `time` `param` `result` `container` `config` `net` `adapted` `link` `exchange`
  `livox` `hikvision` `serial` `can` `ci` `layering` `plan` `decision` `readme`
  （`hal`→`adapted`；删 `math` `log` `chassis` `gimbal` `shooter`；补 12 项）；
- **前向合规规则**（替代本文件早前「沿用最接近的既有 scope」的口径——该口径实测产出
  0/39 合规，已证明不可执行）：`type` 只取 `feat` / `fix` / `docs` / `style` /
  `refactor` / `perf` / `test` / `chore`（CI 配置用 `chore(ci)`，不用 `ci(...)`）；
  `scope` 取模块名，跨层/跨包重构取 `layering`，CI 取 `ci`，文档取 `plan` /
  `decision` / `readme`；有 `scope` 必须写，不留空；
- 本仓**无 commitlint 门禁**（无 `.commitlintrc` / `.gitmessage` / hooks）。本次不添加：
  39 个历史提交会让门禁直接红，且词表仍在变更期。建议词表合入后再加
  `commitlint --from origin/dev`。

### Adapted 死代码删除：`livox_packet_kind()` / `LivoxPacketKind`

Decision:
- 从 Adapted 公共头 `adapted/livox_packet_error.hpp` 删除 `enum class LivoxPacketKind`
  （`kPointCloud` / `kImu` / `kUnsupported`）与函数声明
  `LivoxPacketKind livox_packet_kind(std::uint8_t data_type) noexcept`；
- 从 `src/adapted/livox_packet_error.cpp` 删除其定义；
- 从 `test/adapted/livox_packet_error_test.cpp` 删除 `AdaptedLivoxPacketError.PacketKindClassification`
  这个用例（6 条断言），其余「厂商码 → `ErrorCode` 翻译」用例原样保留；
- 同文件的 `livox_packet::kDataType*` 与 `kPacketHeaderBytes` **不动**——第三方审计 P2-5 另一
  （驱动侧不再自带重复协议常量）已在先前的提交里收敛，本条只清死代码。

Reason:
- **零调用**：全仓生产代码没有一处调用 `livox_packet_kind()`，唯一使用方是本条的测试断言——
  自己写、自己测、无人用，是审计 P2-5 指出的死代码；
- **README 无此需求**：`README.md` 是本仓唯一需求来源，其中没有「按 `data_type` 给包分类」
  这一条，保留它就是实现一个不存在的需求；
- **全工作区零引用**：在 RoboMaster 下所有 `diesel_*` 仓里 grep `livox_packet_kind` 与
  `LivoxPacketKind`，除本仓源码/测试外无命中（仅在 `.dsh-tmp/` 的历史安装前缀里见到旧头副本，
  属构建产物）；
- 不采用「让 `packet_parser` 真正调用它」的方案：驱动侧只需区分 IMU 与点云，
  `data_type == livox_packet::kDataTypeImu` 一行已经足够，为一个无人用的分类函数去给解析器
  增加一层间接调用是**纯粹的增风险**——死代码的正确处置是删除，不是给死人找活干。

Alternatives:
- 让驱动包解析器改为调用 `livox_packet_kind()`：见上；还会让「包分类」这个纯协议判断
  被迫承担驱动侧的策略含义（`kUnsupported` 在驱动里对应丢包，在 Adapted 里只表示枚举外）；
- 保留但标注 `@deprecated`：留下一个零调用、无需求支撑的公共符号，后来人仍要花时间判断它该不该用。

Rejected:
- 保留枚举、只删函数：枚举无函数就无取值来源，仍是无用 API。

Consequences:
- 这是一处**破坏性公共 API 删除**：本仓内无调用方，但若仓库外存在使用方（本轮 grep 未发现），
  升级后会编译失败——按本仓惯例明确记在此处而不是悄悄删；
- **若将来确需按 `data_type` 分类**，必须在 Adapted 层重新设计（含 `kUnsupported` 与
  `LivoxPacketKind` 的边界含义）并**先在 `README.md` 补需求**，不得靠恢复这个符号来绕过需求流程。

### P0-2：`RosSource` 构造函数公开 → 单消费者契约可被绕过，收口为 `private`

Decision:
- `RosSource` 的构造函数从 `public` 改为 `private`，`friend make_ros_source(...)` 是唯一构造入口；
  ipc 侧早已把实现类 `PassthroughSource` 关在 `.cpp` 匿名命名空间里，两边现在同一套收口方式；
- 工厂里**不能用 `std::make_unique`**，改回 `std::unique_ptr<T>(new T(...))`；
- 新增编译期断言 `!std::is_constructible_v<RosSource, …>`（`RosSourceConstructorIsNotPublic`）
  与行为用例 `FactoryIsTheOnlyWayToBind`。

Reason:
- 评审 `hxsdds` 在 PR #18 上指出：构造函数公开时，调用方可以完全绕开 `make_ros_source()`，
  而绑定表只在工厂里登记，于是同一台 `Camera` 能被一个 `RosSource` 和一个 ipc `Source`
  同时持有、两边并发 `read()` —— **`architecture_layers.md` §6.1 的单消费者契约静默失效，
  且没有任何错误信号**。本轮在 `f640f84` 上用探针复现：直接构造后再 `make_source()` 仍返回成功。
- 这不是「用起来别扭」，而是**契约可以被合法地绕过**：头文件把构造函数列在 `public:` 段，
  就等于对外承诺了一个不登记绑定的入口。
- `make_unique` 不能用是语言层面的必然：它在 `std::unique_ptr` 的实现内部执行 `new T(...)`，
  访问权属于标准库模板而非友元函数，`friend` 授权不生效（本轮构建实测报
  `is private within this context`）。

Alternatives:
- 保留 public 构造函数、在构造函数体里自己登记绑定：工厂路径会重复登记，且构造失败时的
  回滚语义与「构造成功才登记」相冲突；
- 改用 `detail::` 命名空间下的构造辅助类：多一层间接，收益与 `friend` 相同；
- 只在文档里写「请勿直接构造」：评审发现的行为就是绕过约定，文档约束不了编译器。

Rejected:
- 用 `std::make_unique` 配合友元：语言层面做不到，见上。

Consequences:
- **破坏性接口变更**：仓库内无任何直接构造 `RosSource` 的调用方（`grep` 确认），
  仓库外若存在使用方，升级后会编译失败——按本仓惯例明确记在此处；
- 验收判据 #4 同步收窄为三条（拒绝第二个、析构后可重建、构造入口唯一），
  前两条只验「拒绝」会让「永不解绑」与「可绕过」两种实现在判据下都全绿；
- 变异验证：把构造函数改回 `public` 会让 `ros_time_test.cpp` 的 `static_assert` 立即编译失败，
  CI 直接从编译阶段拦住，不依赖任何人记得去跑运行期用例。

---

## Decision

Date: 2026-12-12

Context: 组织仓 `ZQU-Foray/.github` 的 #26（2026-12-11T09:25Z 合并）删除了 4 个单仓专用
reusable workflow：`ci-cxx-cmake` / `ci-cxx-sdk` / `ci-check-dir-layout` /
`ci-check-layer-gate`。`dev` 的 `.github/workflows/ci.yml` 仍 `uses` 这四个文件，
而 `uses` 的解析发生在 workflow 启动之前——引用不存在的 reusable workflow 会让**整个
workflow** `startup_failure`，连原本正常的 `lint-python` / `cxx` 也拿不到结论。
`main` 上 PR #30 已把这 4 处 `uses` 删掉，workflow 能启动了，但四类检查随之消失。

Decision: 把这四类门禁**收回到本仓内联**（`cxx-cmake`、`cxx-sdk-hikvision`、
`cxx-sdk-livox`、`check-dir-layout`、`check-layer-gate`）。其中目录规范与依赖方向的判定
逻辑落到 `scripts/ci/check-dir-layout.sh` 与 `scripts/ci/check-layer-gate.sh`，
`ci.yml` 只负责调用；两个脚本都带 `--self-test` 负例自检，CI 作业**先跑自检、再跑真实校验**。
公共门禁（`lint-python` / `test-python` / `cxx` / `ros2`）继续走组织仓剩余的 4 个
reusable workflow，不复制进本仓。

Reason:
- `startup_failure` 是 workflow 级失败：它不会把已有检查跑红，而是让所有检查一起消失。
  用「删引用」修它只能换来一个没有门槛的绿，所以必须同时把检查补回来。
- 这四类检查依赖本仓的布局知识（`src/<包名>` 树、`.diesel-layer` 的层号、两个驱动包的
  SDK 组合与探测口径）。把它们继续放在组织仓，等于让组织仓维护一份只对本仓成立的规则；
  org #26 的删除与「公共门禁集中、单仓专用门禁下沉」的边界一致，不应逆向恢复。
- 内联后规则与本仓目录约定同仓演化：改布局时同一个 PR 里改脚本即可，不需要跨仓 PR +
  等组织仓发版，也不会再出现「组织仓删了/改了、本仓 CI 静默失效」这种跨仓耦合故障。
- 判定逻辑放进脚本而不是 `run:` 内联，是为了能在本地原样重放
  （`bash scripts/ci/check-dir-layout.sh`）——CI 与本地同源，且能被 `--self-test` 覆盖。
- `--self-test` 针对的是门禁脚本自身的退化风险：脚本随仓演化，若有人把 glob 或正则写错，
  真实校验会**恒绿**而没人发现。自检在临时目录造最小结构、注入一次已知违规，并要求脚本
  对违规返回非零；「注入违规后仍然绿」本身就让自检失败。这等于给门禁脚本加了单测。

Alternatives:
- 恢复组织仓的 4 个 reusable workflow：与 org #26 的决策相反，且本仓无权要求组织仓为
  单个仓的布局保留专用模板。
- 只删 4 处 `uses`（`main` 上 #30 的做法）：workflow 不再 `startup_failure`，但四类检查
  彻底消失——用删检查换来绿，与 Issue #29 的目标相反。
- 判定继续写在 `ci.yml` 的 `run:` 里：无法本地重放、无法自检、每次改规则都要靠推 CI 验证。

Rejected:
- 用 `continue-on-error` / `if: false` / 注释掉步骤让作业「绿」：检查在名义上存在、实际
  不再拦截，比删掉更糟。
- 引入 action 市场的第三方目录规范 action：新增依赖，且无法表达本仓 `.diesel-layer` 规则。

Consequence:
- 本仓 `ci.yml` 从「纯 caller」变成「caller + 5 个内联作业」，这 5 个作业由本仓维护；
  组织仓只剩 `ci-cxx` / `ci-lint-python` / `ci-ros2` / `ci-test-python` 四个通用模板。
- 新增 `scripts/ci/` 两个脚本（只用 bash + git + grep + cmake/ctest），无第三方依赖。
- `check-dir-layout` / `check-layer-gate` 各多一步自检（数秒），换来「门禁脚本自身不会
  静默失效」的长期保证。
- 内联的 `cxx-cmake` 保留「仓库里有 `CMakeLists.txt` 但 `src/` 下一个已知包都没探测到
  就报错」的口径：探测路径写错时作业必须红，不得以「跳过」姿态通过。

---

## Decision

Date: 2026-12-12

Context: `dev` 的 `cxx` 作业里 `lint-c` 用固定版本的 `clang-format` 跑
`--dry-run --Werror`，当前在 25 个入库 C/C++ 文件上报违规（`core` 的 link/net/hal 实现与
测试、两个驱动的实现与 mock）。格式门禁是契约，不能靠放宽配置或加白名单绕过。

Decision: 用与 CI 相同的 23.1.5 对**只报违规的 25 个文件**执行 `clang-format -i`，
收敛到 `.clang-format` 声明的风格；不动任何逻辑，不做与格式无关的重构。改完
`git ls-files -z -- '*.c' '*.h' '*.cc' '*.cpp' '*.hpp' | xargs -0 -r clang-format --dry-run --Werror`
必须 exit 0。

Reason:
- 门禁已经在 CI 上拦截合并，红着只是把成本推给下一个 PR；一次性收敛后新增代码只需遵守
  同一份 `.clang-format`。
- 只改报违规的文件（而不是全仓 `clang-format -i`），把 diff 限制在门禁实际要求的范围内，
  review 时能确认「改动全部来自 clang-format」。

Alternatives:
- 在 `.clang-format` 里放宽规则（例如 `ColumnLimit: 0`）让存量通过：等于把风格契约改成
  「现状」，后续无法再约束新代码。
- 给存量文件加 `// clang-format off`：把违规固化进源码，且新代码照抄会继续违规。

Rejected:
- 借格式修复顺带改逻辑或重命名：混合 diff 无法 review，也无法用「重新格式化应幂等」验证。

Consequence:
- 25 个文件的 diff 全为格式（换行/缩进/对齐/同块 include 排序），`git diff -w` 后剩余差异
  只来自被合并或拆分的行；`cxx-cmake` 作业的构建与 ctest 覆盖编译层回归。

---

## 2026-12-12 合并 dev 到三层分支：#32 门禁加固 × #18 布局适配

Context: PR #32（`fix/ci-issue-29`）把四类门禁收回仓内并收敛格式，已 squash 合并进 `dev`；
`refactor/three-layer-architecture`（PR #18）在 `739c9a1` 自带的 `ci.yml` 是内联实现的老版本，
两条线改到同一批文件，PR #18 因此 CONFLICTING。合并时 `ci.yml` 的取舍不能各取一边：
只取 `dev` 会丢掉三层布局适配（ros2 的 `WITH_ROS=ON`、`exchange` 包），只取分支则把
`scripts/ci/*.sh` 自检与 SDK 断言整段回退掉。

Decision: 以 `dev`（#32）的 `ci.yml` 为基线，把 #18 的布局适配**重新落上去**：
- `ros2` 作业取分支侧 `-DDIESEL_PLATFORM_WITH_ROS=ON` 与配套注释（唯一有 ROS 环境的作业）；
- `cxx-cmake` 恢复 `diesel_platform_exchange` 的探测与构建，并显式 `WITH_ROS=OFF`；
- `cxx-sdk-livox` 的边界校验把 SDK `lib` 显式放进 `LD_LIBRARY_PATH`，并**拒绝 `ldd`
  输出 `not found`**（链接期通过、运行期缺库时 ctest 可能假绿）；
- `decision.md` / `tree.md` 取并集，`mock_mvs_api.hpp` 取分支侧的
  `adapted::mvs_failure` 语义（厂商码翻译已迁到 `core/adapted`）。

Reason:
- 门禁与布局适配是**正交**的两件事，谁也覆盖不了谁：`dev` 侧是「检查怎么实现」，
  #18 侧是「仓库长什么样」。以 `dev` 为基线能保证刚在 `#32` 上验证过的加固
  （脚本自检、`[ -x ]` 存在性断言、组织模板格式）不被旧文本覆盖，再叠布局差异，
  冲突面最小且每一处都有明确归属。
- `exchange` 在 `739c9a1` 内联 `cxx-cmake` 实现时被漏掉（`3e2e399` 曾把该包加进
  `build-cmake`，`plan.md` 有记录），但它的 ipc 单测只在无 ROS 形态下跑得起来：
  `ros2` 作业只 `colcon build` 不跑 ctest，且那里 `WITH_ROS=ON`。因此 `cxx-cmake`
  必须显式 `WITH_ROS=OFF` 并跑 ctest，否则这批单测在 CI 上零覆盖。
- 两处 `WITH_ROS` 取值相反是**故意的**，不是需要「对齐」的不一致：一个作业保证
  「无 ROS 也能编」，另一个保证「ROS 通道真的编得过」。互相抄反而会让两边都失去意义。

Alternatives:
- `git merge -X ours/theirs` 一把梭：`ci.yml` 无论取哪边都会丢东西（丢自检或丢布局适配）。
- rebase 分支到 `dev` 上：能避开「合并提交」，但 AGENTS.md 明确禁止非必要 rebase，
  且会让 #18 已有的 commit 哈希失效、评审引用错位。
- 把 `exchange` 留给 `ros2` 作业覆盖：那个作业不跑 ctest，等于没测。

Rejected:
- 为了「两边一致」把 `ros2` 的 `WITH_ROS` 也改成 OFF：那么 ROS 通道在 CI 上永不编译。

Consequence:
- 合并后 `cxx-cmake` 覆盖 4 个包（core / exchange / livox / hikvision），
  `ros2` 作业覆盖 `WITH_ROS=ON` 形态；两种形态各有独立作业，不再互相顶替。
- 冲突解决只在合并提交里发生一次，后续 `dev → 分支` 的合并不再触碰这些段落。

## 2026-12-12 USB3 Vision 控制通道脱离 MVS：边界、依赖与设备红线

Date: 2026-12-12

Context: [Issue #22](https://github.com/ZQU-Foray/diesel_platform/issues/22) 与
[#19](https://github.com/ZQU-Foray/diesel_platform/issues/19) 要求 USB3 相机在**不安装
Hikvision MVS SDK** 的前提下可用。t1/t2 两轮独立真机探路（`.dsh-tmp/usb3-probe/`、
`.dsh-tmp/usb3-verify/`）确认 MV-CS016-10UC 的 U3VCP/ABRM/manifest/GenICam 子集可复现，
同时暴露三条设备侧硬事实：2048 B READ 会把固件打进 wedge（只能拔插）；对本来就是 alt 0 的
控制接口发 `SET_INTERFACE` 会让 bulk 端点 halt；`HeartbeatTimeout` 字段设备返回 `0x8003`
（未实现，45 s 空闲未掉线，更长未测）。落地前 `MvsApi` 是
控制面与取流面绑在一起的 SDK 全量面，`diesel_hikvision_up --transport usb3` 只枚举后打
TODO。本轮分支 `pref/usb3-vision-native`（HEAD `c8d4f17`）按 S0–S3 交付代码。

Decision:

1. **后端边界**：原生通道只接管**控制面**（枚举 / open / ABRM / GenICam 节点读写），
   通过 `detail::NativeMvsApi`（`src/hikvision/native_mvs_api.{hpp,cpp}`）适配到既有
   `MvsApi`；GVSP 取流留待 S4，本轮 `start_grabbing()` / `get_frame()` 恒返回
   `kNotSupported`，错误文案直指 S4、状态机不进入 streaming。**GigE 仍走 MVS**，
   不因本分支改变。暂不把 `CameraImpl` 拆成 `ControlApi` + `StreamApi`：控制-only
   阶段适配器已足够，拆接口等 S4 拿到真实取流需求再冻结，避免空转重构。
2. **后端分派语义**：`detail::make_platform_mvs_api()` 返回 `DispatchMvsApi`，按
   `DeviceDescriptor.transport` 路由——`kUsb3` 只走原生后端、`kGigE` 只走 MVS/stub、
   `kAny` 合并两侧枚举（一侧失败时优先保留非 `kSdkUnavailable` 的真实原因）；
   句柄内记录 backend + inner，后续操作回到创建它的后端。**不新增 `kNative` 传输枚举**：
   `adapted::Transport` 描述设备所在传输层，不是后端选择器；原生后端是否编入由 CMake
   开关 `DIESEL_HIKVISION_NATIVE_USB3`（`AUTO`/`ON`/`OFF`）决定，`AUTO` 找到 libusb 即 ON。
3. **依赖引入**：新增 **libusb-1.0**（backend objects，`pkg-config libusb-1.0`）与
   **zlib**（core objects，manifest 的 stored/deflate 解压）。理由：USB3 Vision 必须直接
   收发 U3VCP 帧，libusb 是唯一稳定的用户态通道；zlib 是 manifest ZIP 的最小依赖。
   许可证为 libusb **LGPL-2.1**、zlib **zlib License**，均为动态链接、不修改上游源码。
   版本基线（本机实测）：libusb **1.0.25**（Ubuntu `2:1.0.25-1ubuntu2`，
   `pkg-config --modversion libusb-1.0`）、zlib **1.2.11**（Ubuntu `1:1.2.11.dfsg-2ubuntu9.2`）；
   CI 已安装 `libusb-1.0-0-dev` / `zlib1g-dev`。**不 fork 现成 U3V 库**（如 Aravis）：
   它们带 GStreamer/glib 与自有取流栈，体积与许可面都超出「只做控制通道」的需要，
   而上游 churn 会把驱动绑到第三方节奏；本仓只移植经两轮实测验证的协议子集。
   注意 zlib 在 `diesel_hikvision_core_objects` 上**无条件链接**（native OFF 也链接），
   因为 manifest 解压属语义层；这是有意的可接受项，不是遗漏。
4. **单次 READ 硬上限 1500 B**：实测单次 READ 2048 B 会让 MV-CS016-10UC 固件 wedge——
   之后所有 U3VCP 事务超时，`libusb_reset_device` / `clear_halt` / drain 全部无效，必须
   物理拔插（`.dsh-tmp/usb3-verify/REPORT.md` §5.2）。因此 `u3v::kSingleReadLimit = 1500`
   （1024/1500 实测稳定，2048 必挂），`LibusbRegisterIo::read()` 在**发帧前**拒绝超限请求
   （`kInvalidArgument`），更大的逻辑读（manifest 100,375 B、XML 1,119,900 B）由上层按
   1500 B 分片。HIL 断言「拒绝时 `commands_sent` 不变」，确保坏请求没有真的发给设备。

> **追记（2026-12-12 审计后更正）：本条的归因是错的。** 主机侧接收缓冲只有 2048 B，而
> `READ 2048` 的 ACK 是 12 B 头 + 2048 B 载荷 = 2060 B 一个 bulk 包；`libusb_bulk_transfer`
> 只收走 2048 B，尾 12 B 滞留端点，此后每个事务都读到上一帧的残尾，表现为「全超时、reset/
> clear_halt/drain 无效」。真机复测 1500 / 2048 / 2060 B 单次 READ 全部成功，`wedges=0`。
> 因此现实现**不在调用侧拒绝 2048 B**：`u3v::kSingleReadLimit = 1500` 降级为「单次申请的分片
> 大小」（时延策略），收帧改为「按帧头声明长度收满」（见文末 §1）。设备侧的真实硬边界是
> 寄存器窗口（`0x60000` 的 manifest 只接受 64 B），不是 2048 B。
5. **ACK 不置 Resend 位、不做自动重发**：t2 在 228+145 条命令上实测 0 次重试，
   设备对 RESEND 的语义未验证。本轮只做：ACK id 错配 → 丢弃并重试（上限 3 次）、
   PENDING → 继续等 ACK、超时 → 有限重试 + 连续超时 wedge 判定并提示拔插。
   风险：真出现链路丢包时只能报错，不能自愈；S5 拿到证据后再决定是否启用 Resend。
6. **claim 后不得对 alt 0 设备发 `SET_INTERFACE`**：`libusb_set_interface_alt_setting(iface, 0)`
   返回 0 之后该接口 bulk OUT/IN 全部 halt，下一次 bulk OUT 报 `LIBUSB_ERROR_IO`；
   `clear_halt` 可恢复，但没有任何理由去发它（U3V 控制接口本来就工作在 alt 0，
   claim 不改 alt setting）。证据：`.dsh-tmp/hil-20261212/probe4.log`（`set_alt0 rc=0` →
   `[B] OUT rc=-1(LIBUSB_ERROR_IO)`）与 `probe5.log`（set_alt 后 clear_halt 恢复、
   再发一次又坏）。打开路径因此从不调用该请求，只保留纯函数
   `alt_setting_change_required(current_alt, target_alt)` 表达「同 alt 不切换」并可单测。
7. **udev 规则与 MVS 共存**：仓内规则 `data/udev/99-diesel-usb3vision.rules` 只匹配
   `SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf"`，设 `MODE="0660"`、`GROUP="plugdev"`；
   不写 `OWNER`/`SYMLINK`/`ENV`、不按 serial 收窄，因此不夺走官方
   `99-hikrobot-usb3.rules` 已匹配设备的归属（本仓文件排序在前，后者最后生效，最终仍是
   `root:plugdev 0660`，实测节点 `/dev/bus/usb/004/006`）。**安装不写 `/etc`**：
   `cmake --install` 只放到 `<prefix>/share/diesel/udev/`，由部署方 `sudo install -m 644`
   + `udevadm control --reload-rules && udevadm trigger` 两条命令完成，提示文案由
   `usb3_permissions` 纯函数生成。规则路径在**配置期**确定：CMake 注入
   `DIESEL_USB3_UDEV_RULE_DIR="${CMAKE_INSTALL_FULL_DATADIR}/diesel/udev"`，运行时按
   环境变量 → 安装目录 → `data/udev/` → 系统目录依次查找；硬编码 `/usr/local` 在 colcon
   前缀下会指错（`c8d4f17` 修）。
8. **PR 目标分支的例外**：本分支的 PR 目标暂为 `refactor/three-layer-architecture`
   而不是 `dev`（AGENTS.md 默认要求 `dev`）。理由：三层重构尚未合入 `dev`，`dev` 上仍是
   `hal::` 旧结构，而 issue #22 通篇按 `adapted::` 与新目录描述；指向 `dev` 会让 diff 里
   混入整次改名。三层重构合入 `dev` 后，本分支 PR 立即改指 `dev`（`git rebase dev` 同步），
   此例外随该次合入一起消失。

> **追记（2026-12-12）：例外已到期并撤销。** #18 已合入 `dev`（`f09c0ff`），本分支已
> `git rebase dev`，PR #33 目标分支改回 `dev`。当前 HEAD 见 `plan.md` 的「当前 HEAD」。

Reason:
- 控制面先行的收益最大：枚举/打开/调参是「相机能不能用」的前置，GVSP 是独立的大工程，
  两者混在一个 PR 里既不可独立回滚，也无法在无取流需求时先交付；
- 保留 `MvsApi` 抽象而不是另起一套 API：`CameraImpl`、`camera_up`、现有 mock 单测与
  GigE 路径可以原样复用，原生后端只是同一接口的另一个实现；
- libusb + zlib 都是系统级小依赖，比 MVS SDK 小两个量级、无需 root 安装、可动态链接，
  符合「不装厂商 SDK」的目标；且 udev 权限交给部署方，运行期不需要特权；
- 1500 B 上限与「发帧前拒绝」把一次不可恢复的设备 wedge 变成一次可读的参数错误，
  代价只是大读多几个事务（HIL 1000 次 READ 90 ms，可接受）；
- 不发 Resend、不发 SET_INTERFACE 是**用证据换确定性**：两个语义都未在设备上验证过，
  宁可少做一步，也不把未验证的请求写进打开路径；
- udev 规则只放宽到 `plugdev` 可读写、不夺权，是为了让 MVS 与原生后端能在同一台机器上
  共存，现场可以逐台迁移而不必二选一。

Alternatives:
- 在 `adapted::Transport` 里加 `kNative`：会让「设备在哪条总线上」和「用哪个后端」两个
  正交概念耦合，GigE/未来其它后端都要跟着改；否决；
- 直接 fork Aravis 或包一层厂商 SDK：前者引入 GStreamer/glib 与自有取流栈，后者正是
  本轮要脱离的对象；都不满足「最小控制通道」；
- READ 2048 失败后重试/reset：实测 reset/clear_halt/drain 全部无效，重试只会把设备
  留在 wedge 里并拖长故障时间；
- 让 CMake `install()` 直接写 `/etc/udev/rules.d/`：越过部署方权限边界，且 colcon/用户
  前缀安装时会污染宿主系统；
- 把权限提示做成 shell 脚本模板：无法单测、路径与文件名容易和规则文件漂移；
  `usb3_permissions` 纯函数 + 共用常量（`kUsb3UdevRuleName`/`kUsb3UdevGroup`）更稳。

Rejected:
- 用 MVS SDK 的 USB3 支持「先跑起来」再替换：与本 issue 目标相反，且无法在无 SDK 机器
  上验证协议层；
- 把 GVSP 取流塞进本轮：工作量最大且完全未验证，会让控制通道的验收被取流风险绑架；
- 用 `/dev/bus/usb` 的 root-only 权限 + `sudo` 运行相机程序：把权限问题转成提权运行，
  与「普通用户设备自举」相悖；
- 以 serial 收窄 udev 规则：换机/换线即失效，且会与官方规则争抢同一设备；
- 把 1500 B 上限做成运行时配置项：现场调大一次就可能 wedge 一台相机，不提供这个口子。

Consequence:
- 现状：`diesel_hikvision_up --transport usb3` 可枚举、open、`apply_config`、读写 GenICam
  节点并给出可读权限诊断；`start()` 明确报 S4。2026-12-12 真机 HIL 47/47 + 15/15、
  `--probe` EXIT=0（`.dsh-tmp/hil-20261212/{hil_attempt2,hil2_attempt2,probe_attempt2}.log`）；
  默认构建 222/222、native OFF 189/189（`.dsh-tmp/reports/verification.md`）。
  **追记**：上述计数与 `.dsh-tmp` 路径均已被审计轮取代——`.dsh-tmp/**` 不入库、不可复现，
  不再作为验收证据；当前计数见 `plan.md`「验证矩阵」，`--probe` 的 GenCP 版本现显示 `1.1`。
- 限制：GVSP 取流、事件通道 `0x82`、心跳/会话、拔插恢复、多相机、时间戳语义均未实现
  或未验证；GigE 路径只做了构建回归。
- 已知技术债（`audit.md` 的 P2 共 21 条，下列 8 条与 USB3 直接相关）：
  `FloatReg` 缺 `register_type` 门；
  `plan_usb3_open` 返回码与头注释不符；未知节点占位文案自相矛盾；factory 内 `fprintf`
  写 stderr；PENDING 超时未按 payload 缩放；ZIP data descriptor/EOCD 无 fixture；
  wedge 统计不对称；`apply_config` 无回滚。
- 文档：`docs/usb3_vision_native_plan.md`（计划 + 验收记录）、`README.md`（设备自举）、
  `docs/driver_deployment.md`（规则与共存）、`docs/driver_hikvision.md`（通道现状）、
  `tree.md` / `plan.md` 同批更新。

## 2026-12-12 PR #33 审计修复：收帧失步的真因、GenCP 版本、导出依赖与运行时回退

Context: PR #33 进评审前做了四路独立审计（u3v 协议 / GenICam 语义 / 集成与安装包 / 仓库与流程）加独立验证复跑，合计 4 blocker / 8 high / 15 medium / 10 low。其中一条 blocker 与一条 high 属于**结论层**错误——「单次 READ ≥2048 B 会 wedge 设备」与「ABRM 版本 0.1.1」——文档、测试注释与 HIL 断言都按它们写，照抄会把错误固化成设计前提。本节记录判据、改动与已知限制；逐条明细在 PR 描述里。

Decision:

### 1. 收帧失步的真因是主机缓冲不足，不是设备 wedge（SPEC-01）

- 判据链：`READ 2048` 的 ACK 是 12 B 头 + 2048 B 载荷 = 2060 B，单个 bulk 包；旧
  `kReceiveBufferSize = 2048` 只收走 2048 B，尾 12 B 滞留端点；旧 HIL 日志自己记着
  `received=2036`（= 2048 − 12）；另一次复现里 12 B 申请对 16 B ACK 直接返回
  `LIBUSB_ERROR_OVERFLOW(-8)`。此后每个事务都读到上一帧残尾，表现为全超时、`reset` /
  `clear_halt` / drain 全部无效——看起来像设备 wedge，实际是主机没把帧收完。
- 改动：`receive_frame()` 首轮申请整缓冲，按帧头 `size` 收满，后续只申请差额（单帧最多
  `kMaxFrameTransfers` 次）；`kReceiveBufferSize = kHeaderSize + kMaxPayloadSize`，并用
  `static_assert` 守住「单次分片必须放得进缓冲」；删去「2048 必 wedge / 必须拔插」的文档
  与夹具断言。
- 真机：1500 / 2048 / 2060 B 单次 READ 全部成功，`wedges=0`；`≥4096 B` 设备不回应，但链路
  自行恢复（不是 wedge）。设备侧的真实硬边界是寄存器窗口：`0x60000` 的 manifest 只接受
  64 B，`0x100000` 数据区可读任意分片。
- 语义保留：1500 B 仍是默认分片大小（时延策略，不是设备上限）；`transact` 对坏帧、迟到
  id、未知 PENDING 的丢弃与计数语义不变。

### 2. GenCP 版本从 0.1.1 更正为 1.1（SPEC-02）

`0x00010001` 不是「0.1.1」。GenCP 1.1 把版本打包成 16 bit Major + 16 bit Minor，解码应为
`major = v >> 16`、`minor = v & 0xffff`；测试里固化的旧断言一并改。`gencp_version_supported()`
的数值下界（`0x00010001`）不变，真机 ACK 值就是它，行为无回归。README/PR 里「ABRM 0.1.1」
的表述是错的，已全部更正为 GenCP 1.1。

### 3. GenICam 数值边界：XML 不可信 → 回绕语义 + 聚合上限（GCV-H1/H2）

- 表达式：C++ 有符号整数溢出是 UB，`INT64_MAX + 1` 被 UBSan 抓到，且在实际机器上回绕成
  `INT64_MIN` 却静默成功——设备 XML 里一个越界常量就能让 `apply_config` 写入错误值。
  改为显式 64 bit 回绕（`memcpy` 位解释 + `wrap_add/sub/mul/neg`），`INT64_MIN` 的除法、
  取模、取负按回绕定义，除 0 仍报错。
- ZIP：manifest 来自设备，是不可信输入。除单条 64 MiB 上限外新增**聚合上限** 64 MiB（按
  `uncompressed_size` 在解压前累计判定），杜绝「多条 64 MiB 条目 × 数千条」的放大。

### 4. 导出接口补依赖、USB3 增加运行期回退（I-1/I-2/I-3）

- 导出：core 的对象代码无条件把 `ZLIB::ZLIB`、native 打开时把 `PkgConfig::LIBUSB` 以
  `$<LINK_ONLY:...>` 带进导出接口。而 `Config.cmake.in` 只 `find_dependency(Threads)` /
  core / MVS——**native OFF 的安装包在无 MVS 的机器上 `find_package` 成功、链接期报
  「找不到 -lZLIB::ZLIB」**，是可复现的 blocker（CI 只 grep SDK 绝对路径，所以全绿隐身）。
  修法：无条件 `find_dependency(ZLIB)`；native 包内 `find_dependency(PkgConfig)` +
  `pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)` 重建同名导入目标（导入
  目标只能由 `pkg_check_modules(IMPORTED_TARGET)` 产生）；`package.xml` 补 `zlib` 与
  `libusb-1.0-dev`。CI 增「tools 真的编」与「两个安装包各被一个独立 consumer 用起来」两个
  step。
- 回退：默认语义不变（USB3 走原生），新增 `DIESEL_HIKVISION_USB3_BACKEND=mvs` 回到 PR 前
  行为（USB3 交给 MVS / 未编译即 `kSdkUnavailable`），失败消息自带「已由环境变量切回 MVS」
  提示。不新增 `Transport` 枚举——上一轮已裁决 `kNative` 会耦合「设备在哪条总线」与「用哪个
  后端」两件正交的事。

### 5. `kAny` 枚举按 serial 去重、库内不再打 stderr（I-3 Medium）

同一台相机在 MVS 侧与原生侧各出现一次时按非空 serial 合并、USB3 优先；空 serial 不去重
（不同设备可能都没有 serial）。库路径不打 stderr——`CAM-API-002` 的约定是库不写日志，失败
原因保留在 `Error.message`。

### 6. 文档与证据口径（R3 系列，治理）

- `.dsh-tmp/**` 被 gitignore，其中的报告 / 日志 / 日志行号**不能**充当验收证据。文档只保留
  可复现命令与稳定数字（帧长、节点数、设备 serial），不写死日志路径。
- README 依赖表补 zlib / libusb；`DIESEL_HIKVISION_NATIVE_USB3=AUTO` 的前提是 **libusb**，
  不是 MVS SDK；PR 正文的「基于 refactor 分支、多 47 提交」「ABRM 0.1.1」一并重写。
- 分支口径：PR 目标为 `dev`；上一节的「指向 refactor 分支」例外随 #18 合入 `dev`（`f09c0ff`）
  而失效，本分支已 `git rebase dev`。
- commit scope：`foray_docs/repository_structure.md` §6.6 的 `diesel_platform` 词表
  （time/math/param/log/hal/chassis/gimbal/shooter/serial/can）里**没有** hikvision，但 driver
  已从三层架构拆包，词表滞后。本 PR 继续用 `hikvision`，并把「词表需补 driver scope」记在
  这里，待 `foray_docs` 更新。

Reason:

- 结论层错误比实现 bug 危险。文档、测试与 HIL 断言全引用「2048 必 wedge」，评审者会把它当
  设计前提；纠正归因后，代码改动只是「把一帧收满」，测试从「必须拒绝 2048」变成「2048 与
  2060 必须成功」——护栏方向正好相反，不写清楚就会被下一个人改回去。
- 导出依赖是「装上就坏」，且只在消费者工程里暴露；必须由 CI 用独立 consumer 覆盖，不能靠
  肉眼。包安装路径的正确性不能只测「能装」，要测「别人能用」。
- 运行时回退是给现场留的唯一安全阀：原生通道的取流、多相机、长稳都没验证，环境变量比编译
  期开关能救急（现场不改构建就能回到 MVS）。

Alternatives:

- 保留调用侧 1500 B 拒绝、只在文档里改口：会让 2048 / 2060 的合法请求永久失败，等于用参数
  错误掩盖缓冲缺陷；否决。
- GenCP 版本改成「未知」：ABRM 字段语义由规范固定，硬件返回 `0x00010001` 完全可解释；报
  `0.1.1` 会让读日志的人误判设备代际。
- 在 `Config.cmake.in` 里 `find_package(libusb)`：libusb 没有官方 CMake config，只有
  pkg-config；除非自写 `FindLibusb`，否则找不到。
- `kAny` 单侧失败改打 ROS 日志：库层不依赖 rclcpp 日志（`CAM-API-002`），`Error.message`
  是唯一不破层级的落点。

Rejected:

- 用 `-fwrapv` 掩盖公式溢出：只对整数溢出有效、依赖编译器开关，而且会把「越界」伪装成
  正常值。
- manifest 解压改成流式：ZIP 只有一份、总量已知，聚合上限 + 一次解压已足够；流式会引入
  ZIP64 / 流偏移的新复杂度，收益不明。
- 把本 PR 拆成「代码修复 PR + 文档 PR」：文档描述的就是本 PR 的代码与实测，拆开会出现两边
  都不完整的中间态。

Consequence:

- 已修：SPEC-01/02、GCV-H1/H2、I-1/I-2/I-3、R3-01/03/04，外加 R3 high 里的 README 依赖表、
  `net_bootstrap.md` 过期描述、`usb3_permissions` 二进制口径。R3-02（README 在功能提交内改写
  需求原文）按「文档同步」处理并在此留痕：README 是本仓唯一需求来源，功能落地后回写实现事实
  属于文档同步；此后如再改需求语义，须单独 PR。
- 未修、已进「已知限制」：GCV-M3～M5（pMin/pMax/FpsUnit 宽度、StructReg 子寄存器、静态
  Min/Max/Inc 钳位）、SPEC 余项（RESEND 仍不置位、PENDING 超时未按 payload 缩放）、udev
  路径配置期烤死、`--frames` 对 usb3 静默忽略、MVS 真链接机的 `mvs` 端到端、多相机 HIL、
  GitHub 托管 CI 实跑。
- 验证矩阵见 `plan.md`：普通 / ASan+UBSan / native OFF / tools ON / consumer 双形态 / 真机 HIL。

Doc: `README.md`、`docs/driver_deployment.md`、`docs/usb3_vision_native_plan.md`、
`docs/net_bootstrap.md`、`docs/driver_hikvision.md` 同批回写；`plan.md` / `tree.md` 同步。

## 2026-12-13 USB3 Vision GVSP 取流（S4）：设备协商、起流顺序与端点 halt 红线

Context: S3 交付后 USB3 控制通道（ABRM/manifest/GenICam 节点）已可用，但 `start_grabbing()` /
`get_frame()` 恒返回 `kNotSupported`，`--probe` 只证明控制通道。S4 要在不装 MVS SDK 的前提下
用 libusb 直接打通 GVSP：读 SBRM/SIRM、协商 SI、起流、收 UVSP leader/payload/trailer、组装
`Frame` 并映射到 `MvsApi`。真机 MV-CS016-10UC（`2bdf:0001`，S/N `DB2967158`，USB3 super
speed）上先用独立 spike（`.dsh-tmp/s4/grab2.cpp` / `grab3.cpp` / `grab4.cpp`）试错，得到三条
硬约束后才落进 `u3v/stream.{hpp,cpp}`。本节记录设备侧事实与踩坑，避免后来者按「直觉上更合理」
的顺序改回去。

Decision:

### 1. SI 参数按设备载荷要求与主机 16 KiB 上限协商，主机不重排包长

- 设备在 SIRM 中上报 `RequiredPayloadSize=1,555,200`、leader 52 B / trailer 32 B 与对齐
  要求；主机按单次 bulk IN 上限 16 KiB 切分后，协商值落到 `payloadTransferSize=16384`、
  `payloadCount=94`、末块 `Transfer1Size=15104`（`Transfer2Size=0`），整帧
  `16384 × 94 + 15104 = 1,555,200 B`；SIRM 地址由 SBRM+`0x20` 给出（本机 `0x62000`，
  SBRM 由 ABRM+`0x1d8` 读出为 `0x50000`）。
- `compute_si_parameters()` 只做「设备要求 ∩ 主机单次传输上限 16 KiB」的裁剪与对齐，
  然后把同一组值写回 SIRM 的 MaxLeader/PayloadSize/PayloadCount/Transfer1/Transfer2/
  MaxTrailer；host 不把 94 个 16 KiB 包合并成 1 MiB 单包，也不自行改变包数。
- 依据：U3V 1.1 的 SI 协商里，设备用 `RequiredPayloadSize` 给出整帧载荷，单块尺寸不得
  超过主机单次 bulk IN 能力（本实现 16 KiB），所以 `payloadTransferSize` 是「设备要求 ∩
  主机上限」的结果；host 自行合并包长或改包数属于协议违约。

### 2. 起流顺序：Stop → Start → 写 SI → Control=1，缺一即超时

- 实际顺序（`UvspSession::start()`）：
  1. 读 SBRM（ABRM+`0x1d8`）→ 读 SIRM（SBRM+`0x20`）→ 读 Info/RequiredPayload/
     RequiredLeader/RequiredTrailer；
  2. 写 `AcquisitionStop=1`（`0x00030808`）；
  3. 写 `AcquisitionStart=1`（`0x00030804`）；
  4. 依次写 SIRM 六个 SI 字段（MaxLeader → PayloadSize → PayloadCount → Transfer1 →
     Transfer2 → MaxTrailer）；
  5. 写 SIRM `Control=1`（`0x62004`），此后才从数据端点 `0x83` 收流。
- `AcquisitionStop=1` 必须最先做：清掉上一次会话遗留的流状态；跳过后直接 Start 或先写 SI，
  设备会以 `LIBUSB_ERROR_TIMEOUT` 拒绝后续 bulk 读。
- `Control=1` 必须是最后一步：它才是设备「开始往 iface2 发包」的开关；提前写会让 SI 写入
  与已启动的流竞争。
- 任一步失败都走 `rollback()`：`AcquisitionStop=1` + `Control=0` + 清数据端点 halt，
  尽力把设备恢复到可再次 `start()` 的状态。

### 3. 起流路径禁止二次 `clear_halt(0x83)`：这是 S4 最贵的坑

- 失败现象：在 `AcquisitionStart=1` 之后、`Control=1` 之前调用
  `libusb_clear_halt(handle, 0x83)`，该相机**彻底不出流**。真机 spike
  `.dsh-tmp/s4/grab4.cpp` 记录：`frame 0 leader rc=-7`（`LIBUSB_ERROR_TIMEOUT`）、
  `ok=0/20`（20 帧全失败）；对照未二次清 halt 的版本可正常出流。
- 规则：数据端点 halt 只在 `open_libusb_channel(..., kStreaming)` claim 接口后清**一次**；
  起流路径（Start 之后、Control=1 之前）绝不再清。`stop()` 与 `rollback()` 里清是安全的——
  此时流已停，端点不再承载数据。
- `UvspFrameReader` 在 leader/payload/trailer 的 magic 或长度不符时也会清一次 halt 试图
  重建会话；只有「leader 首字节超时」是直接报 `kTimeout` 不清，leader/payload/trailer
  已读到一部分后再超时会被转成 `kInternal` 并走同一清 halt 路径。这次 mid-stream 清
  halt 的副作用**没有真机证据**，
  若它导致设备停流，后续只会表现为 `kTimeout`，列为 S5 待验证/改进项。
  另：payload/trailer 首块即 0 B 超时也会走清 halt 路径（返回 `kTimeout`），与上述未验证
  副作用同源。
- S5 遗留：错误码跨后端语义——原生运行期不支持 PFNC 返回 `kNotSupported`，MVS 配置期
  返回 `kUnsupportedFormat`，S5 统一（清单见 `plan.md`）。
- 推测原因是 clear_halt 复位了数据端点的 toggle/流状态，而设备在 Start 后已进入发送态，
  主机侧复位会让设备侧状态机卡死。没有在固件层证实，但现象可稳定复现，按红线处理。

### 4. 像素格式以 leader 的 PFNC 码为准：BayerRG8，只接 8 bit/pixel

- 设备实际上报 `pixel_format = 0x01080009`，即 PFNC **BayerRG8**；交接文档写的
  Mono8 `0x01080001` 是错的。若按 Mono8 解释，1440×1080 的字节数虽然对得上，但图像内容
  会被当成灰度，颜色信息全丢。
- S4 只接受 8 bit/pixel：Mono8 `0x01080001`、BayerGR8 `0x01080008`、BayerRG8
  `0x01080009`、BayerGB8 `0x0108000A`、BayerBG8 `0x0108000B`；10/12 bit 打包格式
  返回 `kNotSupported`，错误信息带像素格式原值、PFNC 名称与支持列表。
- 驱动不做去马赛克/色彩转换，Bayer 数据原样交付，由上层决定如何解释；`Frame` 的
  `pixel_format` 保留 PFNC 码，`stride` 按 `width`（8 bit）填。

### 5. 数据通道抽象：`StreamEndpoint` 注入，不改既有 ABI

- 新增 `u3v::StreamEndpoint` 接口（`data_endpoint()` / `receive_data()` /
  `clear_data_halt()`）与 `BulkChannel::stream_endpoint()`；`LibusbBulkChannel` 实现它，
  `LibusbRegisterIo::stream_endpoint()` 转发。
- `open_libusb_channel(bus, address)` 原签名与行为保留（等价 `kControlOnly`），新增带
  `ChannelMode` 的重载；`kStreaming` 才 claim iface2 并发现 `0x83`。打开失败/无数据接口
  时 `kNotSupported`，不假装成功。
- 协议层 `UvspFrameReader` / `UvspSession` 只依赖 `StreamEndpoint` + `RegisterIo`，
  不 include libusb；离线单测用 `FakeStreamEndpoint` 注入脚本化 bulk IN，无需相机即可覆盖
  起流顺序、超时、失步清 halt、trailer 校验等路径。
- 构建归属：`DIESEL_HIKVISION_NATIVE_USB3=OFF` 时 `transport` / `control` /
  `native_mvs_api` 由 CMake 从目标源列表裁掉（`stream.*` 仍编入
  `diesel_hikvision_core_objects`），不是 `#if` 条件编译；帧缓冲由 `NativeMvsApi` 内部
  spare 帧池组装，`camera.cpp` 再拷入 `FramePool` 槽位，不是 `FramePool` 直接出帧。

### 6. CLI 只保留 `--frames` 与 `--probe`，probe 必须真取一帧

- USB3 取流入口是 `camera_up --transport usb3 --frames N`；**没有** `--grab` 别名，
  避免再造一套只对单传输有效的参数。
- `--probe` 不再只打开控制通道：它 `start()` 后真的读一帧，成功打印
  `控制通道 + GVSP 取流 OK（WxH seq=... dev_no=...）` 并 EXIT=0，失败按错误码退出。
  这样 S3 的「控制通道 OK」不会掩盖取流路径的回归。
- `--frames` 在 USB3 上不再静默忽略（M16 遗留的已知限制就此销账）；GigE 与 USB3 共用
  `grab_frames()`、同一套统计与帧率输出。

Reason:

- 设备负责包尺寸是 U3V 的协议边界，不是性能选项。主机擅自合并成 1 MiB 时，设备不会返回
  参数错误，而是直接不响应 bulk 读，现场只会看到「超时」，很难反推到 SI 协商。
- 起流顺序错与 halt 清错的表现都是 `LIBUSB_ERROR_TIMEOUT`，但根因不同：前者是设备状态机
  没准备好，后者是主机把设备发送态打停。两者混在一起会让后来者用「再清一次 halt」掩盖
  顺序问题，越修越坏。
- 像素格式必须信设备而不是交接文档：文档是人对设备的二手描述，leader 里的 PFNC 码是设备
  自己报的。按错误格式解释不会报错，只会静默产出错误图像，比崩溃更难发现。
- `StreamEndpoint` 把 libusb 挡在协议层外，S4 的核心逻辑（协商、组帧、顺序）才能进
  `core_objects` 并在 CI 里无相机覆盖；否则每次回归都要占真机。
- probe 的职责是「证明这条路径能出图」，不是「证明设备能打开」。S3 已经证明后者，S4 若仍
  只验控制通道，等于没有验收。

Alternatives:

- 1 MiB 单包 / 减少包数：能少几次 bulk 传输，但设备拒收（bulk 读超时）；已实测否决。
- 先写 SI 参数再 `AcquisitionStart`：看似「先配置后启动」更自然，设备同样超时；顺序必须
  按设备要求。
- 起流前「保险起见」再清一次 halt：在这台相机上直接导致 0 帧，是本里程碑最贵的错误。
- 沿用交接文档的 Mono8：会让 BayerRG8 被当灰度交付；必须按实机 leader 修正。
- 为取流另起一套 `NativeMvsApi` 接口：改动面大且会分叉 `MvsApi` 语义；`StreamEndpoint`
  注入已够。
- 增加 `--grab` 别名：多一套 CLI 表面，收益为零。

Rejected:

- 超时后自动 `clear_halt` 重试：会掩盖起流顺序/halt 时机的真因，且可能把设备打进必须拔插
  的状态；只在失步（magic/长度不符）时清 halt，并由 `UvspFrameReader` 明确报错。
- 在驱动里做 Bayer→RGB / 去马赛克：属于上层成像链路，S4 只负责把设备字节原样搬出来。
- 按帧字节数猜像素格式：BayerRG8/GR8/GB8/BG8 长度完全相同，猜不出来；必须读 leader 的
  PFNC 码。
- 主机侧重新切包以追求更大 transfer：设备已固定 16 KiB 分片，host 重切只会制造短包/超时。

Consequence:

- 代码：新增 `u3v/stream.{hpp,cpp}`（SI 协商、UVSP 解析、帧组装、取流会话，进
  `diesel_hikvision_core_objects`，不依赖 libusb）；`u3v/transport.*` 增加
  `ChannelMode`/`StreamEndpoint`/`stream_endpoint()` 与三参 `open_libusb_channel`
  重载；`u3v/control.*` 的 `open*()` 接受 mode 并暴露 `stream_endpoint()`；
  `native_mvs_api.*` 实装 `start_grabbing()`/`stop_grabbing()`/`get_frame()` 与 PFNC
  映射；`camera_up.cpp` 的 `--probe` 改为真取帧，USB3 复用 `--frames` 循环。
- 测试：`test/hikvision/u3v_stream_test.cpp` 35 条离线用例（SI 协商、UVSP 解析、
  帧组装/超时/失步、会话顺序、Native 适配），用 `FakeStreamEndpoint` 注入。
- 单测矩阵（2026-12-13）：`build-s4`（`DIESEL_BUILD_DRIVER_HIKVISION=OFF`、
  `DIESEL_HIKVISION_NATIVE_USB3=ON`）**274/274**；
  `build-s4-native-off`（NATIVE_USB3=OFF）**198/198**；`build-s4-on`（真 MVS SDK）
  **271/273**，仅 `PlatformDispatch.HandlesStayOnCreatingBackend` 与
  `PlatformDispatch.RoutesUsb3AndGigEToDifferentBackends` 失败（`MV_CC_EnumDevicesEx2` 报
  `0x8000000C = MV_E_LOAD_LIBRARY`，本机无 MVS 运行库）；基线 `73df980` 同样失败，
  判为环境限制而非回归。dir-layout / layer-gate exit 0；格式门禁由 `484c95d` 对 S4 新增的
  `u3v/stream.cpp` 与 `u3v_stream_test.cpp`（提交时未纳入整仓格式化，共 69 处违规）补跑
  clang-format 23.1.5 后 exit 0，仅格式化、无逻辑改动；补跑后 `build-s4` 仍 274/274。
- 真机：`--probe` EXIT=0；30 帧 `1440x1080 stride=1440` BayerRG8、`seq=1..30`、
  `dev_no=0..29` 单调，平均 **约 49.5 Hz**（两轮 49.54 / 49.55 Hz，29 帧 / 0.585 s），
  统计 `收 31 帧 / 交付 30 / 丢弃 0 / 超时 0 / SDK 错误 3 / 字节 48211200 / 重连 0`，
  WALL 0.75 s（含 open+close）；连续 4 次会话（probe/grab30/probe/grab30）全部 EXIT=0
  （团队复验另跑 8 次会话 `*_s4_run*.log` 同样全绿），
  无需重插，证明 stop 后可再次 start。当次本地日志在 `.dsh-tmp/hil-streaming/`
  （`probe_run*.log`、`grab30_run*.log`、`uvsp_session_30f.log`、`uvsp_frame0.pgm`），
  按 R3 口径不入库、不作为长期验收证据；可复现命令与稳定数字以本节和 plan.md 为准。
- 上述 `SDK 错误 3` 不来自取流路径：`camera.cpp` 的 `configure_locked()` 调
  `query_tick_frequency()` 依次尝试 `GevTimestampTickFrequency` /
  `TimestampTickFrequency` / `DeviceTicksFrequency`，本机设备 XML 无 tick 频率节点，
  三次读取各记一条错误，故 probe 与 grab 都稳定为 3；`apply_config` 的 optional 节点实测
  为 0 条错误，基线 `73df980` 同样稳定 3 条，属既有诊断口径而非 S4 引入
  （`最后一次 SDK 错误码: 0x00000000`）。
- 设备时间戳只取出未换算（已知缺口）：leader 的 `timestamp` 单调、相邻帧差
  ≈2,018,880–2,018,922 tick（换算约 100 MHz，属推断——设备未上报频率），已映射到 `Frame::device_ticks`；但设备 XML
  无 tick 频率节点，`device_tick_frequency_hz=0`、`device_time_ns=0`、帧 `sync` 恒为
  `host_receive`。要真设备时间需补 tick 频率来源或从相邻帧差分估频，S5 处理。
- 重启会话的已知行为：`stop()` 不排空帧池，紧接着 `start()` 可能先交付 1 帧上一会话的帧
  （实测 `dev_no=10` 即此现象），随后设备帧号从 0 重新计数；影响低，是否在 `start()`
  清池需权衡 S0–S3 语义，留 S5。
- 已知限制销账：`--frames` 对 USB3 静默忽略（M16 遗留）已修；USB3 现在有真实取流。
- 遗留 S5（本里程碑不做）：事件通道 iface1 IN `0x82`、拔插恢复/重枚举、心跳与会话保活、
  多相机并发、长跑稳定性、GigE 真机回归、第二台主机权限路径、MVS 真链接机端到端；
  设备时基换算（tick 频率来源或差分估频）、重启会话的残留帧清理、失步恢复 mid-stream
  清 halt 的副作用验证。
  设备 manifest 区被固件重写的观察项在 2026-12-13 断电重连后 `--probe` 复验 EXIT=0，
  仍留作 S5 韧性观察。

Doc: `plan.md`（M17 交付物、任务列表、Agent State）、`tree.md`（stream 新文件与职责）、
`docs/usb3_vision_native_plan.md` §8 同批回写。

## 2026-12-14 许可证选型：Apache-2.0（PR #35 首发合并前的唯一硬闸门）

Date: 2026-12-14

Context: 本仓此前没有 `LICENSE`，4 个包的 `package.xml` 里 `<license>` 一律是占位
`TODO`。`package.xml` 是 ROS 2 包的元数据契约（format 3），`TODO` 既不是合法 SPDX 标识符，
也让 `rosdep` / bloom / 下游合规扫描拿到一个未定义值。PR #35 是
`release/dev-to-main-20261214` → `main` 的首发合并，合并前必须把许可证落定，否则 `main`
上的「稳定版本」在法务口径上是空白。

Decision: 本仓（含 `src/` 下 `diesel_platform_core`、`diesel_platform_exchange`、
`diesel_platform_driver_hikvision`、`diesel_platform_driver_livox` 四个包）统一采用
**Apache License 2.0**：
- 仓根新增 `LICENSE`，正文取本机 `/usr/share/common-licenses/Apache-2.0`
  （11358 B，sha256 `cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30`），
  逐字不裁剪，含 `APPENDIX: How to apply the Apache License to your work` 与应用样板；
  仅在文末另起一行追加 `Copyright 2026 ZQU-Foray` 与附录的
  `Licensed under the Apache License, Version 2.0 (the "License");` 声明行，正文一字未改
  （`head -c 11358 LICENSE | cmp - /usr/share/common-licenses/Apache-2.0` 通过）。
- 4 个 `package.xml` 的 `<license>TODO</license>` → `<license>Apache-2.0</license>`
  （SPDX 短标识符，与 format 3 的 `license` 字段约定一致），文件其余行零改动。
- 不新增 `NOTICE`：本仓未打包第三方 `NOTICE` 文本，§4(d) 的传播义务不触发；版权行直接落在
  `LICENSE` 末尾，避免多一个容易漂移的并行文件。

Reason:
- **明示专利授权**：Apache-2.0 §3 给出显式专利许可（贡献者就其贡献授予使用者专利许可，
  并随再分发传递），§5 又把「提交即视为按本许可授权」写死。MIT 没有任何专利条款；本仓
  下游是实车/比赛系统（`diesel_localization` / `diesel_vision` / `diesel_auto_aim` /
  `diesel_navigation` / `diesel_decision` / `diesel_robots` / `diesel_ws`），一旦贡献者持有
  相关专利，MIT 下的使用者只能依赖默示许可，风险不可控。
- **与下游 `find_package` 消费兼容**：下游全部以 CMake `find_package(diesel_platform_*)` +
  `target_link_libraries` 的方式消费本仓（静态/动态链接、跑在同一进程内）。Apache-2.0 是
  宽松许可，不要求下游开源、不产生 copyleft 传染，链接形态不受限；GPL-3.0 会让所有链接
  本仓的下游闭源组件（含厂商闭源 SDK 侧代码）无法分发。
- **商标与免责条款完备**：§6 明确不授予商标权，§7/§8 的免责与责任限制适合随实车分发的
  代码；MIT 只有一句话免责。
- **工具链与组织口径一致**：Apache-2.0 的 SPDX 标识符被 GitHub / 打包工具原生识别，
  `package.xml`、`LICENSE`（以及将来若需要的 `NOTICE`）三者口径统一，不必逐包声明例外。

Alternatives:
- **MIT**：最短、最常见的宽松许可，但无明示专利授权，也没有「贡献即授权」的表述；本仓有
  多方贡献（含外部审计与并发提交），专利风险不应转嫁给下游。
- **GPL-3.0**：强 copyleft，与「下游闭源组件 + 厂商闭源 SDK（MVS / Livox SDK2）链接」的
  消费方式直接冲突，等于禁止现有下游使用，不适合作为比赛仓的默认许可。
- **暂不填（保留 `TODO`）**：`TODO` 不是合法 SPDX 标识符，`package.xml` 元数据不完整，
  bloom/打包与下游合规检查都会卡住；首发合并前必须给出确定值。

Rejected:
- 逐包用不同许可证（core Apache-2.0 / 驱动 MIT 等）：同仓混许可会让下游链接时的合规判断
  按包分裂，收益为零、维护成本为正。
- 用「All rights reserved」或自造条款：非 OSI 认可许可，下游法务无法按标准流程消费。
- 在 `LICENSE` 里追加自造例外（如「仅限队内使用」）：与 Apache-2.0 正文冲突，等于改写
  许可文本，那就不该选 Apache-2.0。

Consequence:
- `main` 首发合并后本仓对外许可为 Apache-2.0；Apache-2.0 不要求逐文件版权头，但对外分发
  二进制时须随附 `LICENSE` 全文。
- 4 个包的 `package.xml` 许可证字段可被 `rosdep` / bloom / 下游扫描直接读取；后续新增包
  必须同样写 SPDX 标识符，不得再出现 `TODO`。
- `README.md` 目前没有许可证段落或徽章，本次**不新增**段落（不为许可证扩写 README）；
  将来若加徽章，取值应为 `Apache-2.0`。

Doc: `LICENSE`（新增）、`src/diesel_platform_core/package.xml`、
`src/diesel_platform_exchange/package.xml`、`src/diesel_platform_driver_hikvision/package.xml`、
`src/diesel_platform_driver_livox/package.xml`；`README.md` 无许可证段，未改。

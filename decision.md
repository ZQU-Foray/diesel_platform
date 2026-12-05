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
- 避免在 SDK 回调中加锁或分配；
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
- USB3 只做可见性检测并打印 TODO，协议级自举留到后续单元。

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

## Decision

Date: 2026-12-05

Context:（B3-1）`ConfigResolver::load_file` 对 include 递归没有任何上限，循环引用靠
`std::set<std::string> stack` 检测。B0-1 验收期间漏看的路径上，用户写了一个
自包含链（f0 → f1 → … → fN）时深度无界：ASan 下 237 帧后
`AddressSanitizer: stack-overflow`，进程 139 退出；正常构建则是 SIGSEGV，
没有一行可读错误。

Decision: `ConfigDocument` 新增两个旋钮 `max_include_depth = 32`、
`max_include_files = 1000`；每次 `load()` 为每层新建 `LoadBudget`，超限即
`kSourceFailure` 并写清限制值与旋钮名。深度检查放在循环引用检查**之前**。

Reason:
- 32 的依据是真实配置栈：`shared.yaml` → 机型 → 单机，加条件分支最多 4 层，
  留一个数量级余量，远低于 237 帧的崩溃点；1000 个文件按"每次 reload 全量读取"
  估算，正常配置是百级以内，1000 只拦病态用例；
- 检查必须先于循环检测：菱形 include（A→B、A→C、B→C）在"先查循环"的实现里
  没问题，但"自包含链"若先查循环，错误消息会变成 `include cycle detected`，
  既误导用户（没有循环）又拿不到限制信息；
- 上限做成旋钮而不是硬编码常量，测试可以把 32/1000 压到 3/2 秒级验证边界。

Alternatives:
- 只设深度上限、不设文件数：并发 include 的"宽树"仍可耗尽时间/内存；
- 用迭代式（显式栈）加载代替递归：能从根上消除栈溢出，但要把
  `load_file` 的"先解析 include 再写值"顺序、`stack` 生命周期与错误位置
  全部重写，收益小于风险；
- 把上限写死为常量：测试无法在秒级覆盖边界。

Rejected:
- 不设上限只捕获 SIGSEGV：不是错误处理，且拿不到出错 include 链。

## 已确认遗留
- 错误只报"深度超限"并指向触发超限的那一层文件，不打印完整 include 链；
  需要时可由 `-la` 日志补齐，当前错误消息已足够定位。

## Decision

Date: 2026-12-05

Context:（B3-2）`ParamSpec::hot_reloadable` 默认 `true`，而相机 42 个键里只有部分能经
`Camera::apply` 真正下发。用户热改 `camera.serial` 会成功、日志干净、设备行为
不变——"接受但永不生效"是最难排查的一类现场问题。同时 `CameraTuning` 与
`ParamChange` 之间没有任何库内映射，驱动只能各自抄一份键名表，`-1` 哨兵语义
散落各处。

Decision: `hot_reloadable` 默认改为 `false`；`make_camera_param_schema()` 对
16 个有下发路径的键显式置 `true`；新增公共 API
`hal::bind_camera_tuning(schema, changes)` 与 `hal::tuning_key_spec(schema, name)`。

Reason:
- 在"默认可热改"与"默认不可热改"之间，后者是安全默认：漏标会导致一次明确的
  `kNotHotReloadable` 拒绝（可观测、可修），前者会导致一次静默失效（不可观测）；
- 不引入 `-1` 哨兵作为库级约定：`CameraTuning` 已经是双层 `optional`，
  "负值=清除"由 `bind_camera_tuning` 统一解释一次，驱动不再各自判断；
- 映射从 schema 推导（而非另写一张表），"级"列与 `hot_reloadable` 只有一个来源。

Alternatives:
- 保持默认 `true`，改为在驱动 `apply` 里对不支持的键记警告：警告会被日志淹没，
  且 `ParamManager` 侧仍认为它已生效；
- 把 `hot_reloadable` 设为必填（去掉默认值）：全部既有 `ParamSpec` 构造点都要改，
  收益与默认 `false` 相同而改动面更大。

Rejected:
- 保留 `-1` 哨兵并写进公共头文件：`CameraTuning` 已能表达"清除"，
  再叠加哨兵会出现两种"清除"写法。

## Decision

Date: 2026-12-05

Context:（B3-3）env 层只遍历 schema 中声明的参数，环境里多写的 `DIESEL_CAMRA_WIDTH`
被静默忽略（拼错等于没配）；include 图里两个文件同时给 `camera.width` 时，
后者静默覆盖前者，`provenance` 只留下胜者，无法回答"是谁被顶掉了"。

Decision: `EnvProvider` 增加非破坏性的
`virtual std::vector<std::string> names(std::string_view prefix) const { return {}; }`；
`MapEnvProvider`/`ProcessEnvProvider` 实现之。未认领的 `DIESEL_*` 报
`kUnknownParam`；跨文件/跨层覆盖记入新增的 `ConfigSnapshot::superseded`
（`name`/`source`/`layer`）；新增 `ConfigDocument::ConflictPolicy`：
`kApplyInOrder`（默认，保持已发布语义 + 记录 superseded）与 `kDiagnose`
（本层内同键跨文件即报 `kDuplicateParam`）。

Reason:
- `names()` 带默认实现，第三方 `EnvProvider` 不需要改就能编译，只有实现了它的
  提供者才有"多余变量"检查——检查能力随能力声明开启，而不是要求所有人升级；
- 默认仍是"后者覆盖"而不是直接报错：分层覆盖是配置栈的核心手段，`kDiagnose`
  只为 CI/现场诊断准备；
- `kDiagnose` 只查"本层内跨文件"重复：同一文件经菱形 include 被读两次是合法
  且常见的组织方式，不能算冲突。

Alternatives:
- 一律严格（任何重复键都报错）：`shared.yaml` + 机型覆盖是文档明确支持的用法，
  一刀切会把正常配置判死；
- 只记录不报错：CI 里永远不会有人去看 `superseded`。

Rejected:
- 用 `std::set<std::string>` 记录"已见过"的键（不考虑层）：会把跨层覆盖误报成冲突。

## Decision

Date: 2026-12-05

Context:（B3-4）`normalize_env_key` 把 `.` 与 `_` 都映射成 `_`，于是 `a.b_c` 与
`a_b.c` 共用 `DIESEL_A_B_C`。`apply_env_layer` 按 schema 顺序写值，后写入者
胜出；若两者类型不同还会报一条与真实原因无关的 `kTypeMismatch`。

Decision: 新增 `EnvKeyIndex`（变量名 → 拥有它的参数列表）。env 层应用前检查，
**仅当该变量确实存在于环境中**时报 `kInvalidSchema`，消息写明变量名、
两个冲突参数名与规则 `'.' and '_' both normalize to '_'; rename one of the parameters`。

Reason:
- 参数名规则（点分段 + 下划线）已经是已发布契约，改成"禁止下划线段"会打断
  `hot_reload_example`、`serial.port` 等既有键与上游配置，破坏面远大于收益；
- 改为不可歧义编码（如 `.`→`__`）会改变全部用户的环境变量名，是破坏性变更，
  且要靠文档让用户重学，而碰撞本身极其罕见——只在碰撞发生时报错是性价比最高的解；
- 未设置的变量不构成歧义：只声明两个"会碰撞"的参数（例如同一 schema 里
  `a.b_c` 与 `a_b.c` 都存在，但没人用环境变量配它们）不应失败。

Alternatives:
- 无条件报错（即使变量不存在）：schema 里合法的两个参数名会让整个加载失败，
  等于禁止这类命名组合，比现状更严苛；
- 只发警告：与 B3-3 同理，警告不会阻止错误的生效。

Rejected:
- 按 schema 顺序"先到先得"（当前行为）：结果依赖声明顺序，且没有信号。

## Decision

Date: 2026-12-05

Context:（B3-5）`schema_json` 把点分参数名当作属性名（`"camera.width": {...}`），而
YAML 写的是嵌套映射；再配上 `additionalProperties: false`，任何合法配置都会被
判为"未知键 camera"。这份 schema 本来只供 IDE 提示，但如果它连合法文件都标红，
就等于没有。

Decision: 由点分名构建前缀树后渲染嵌套 `properties`；参数路径上同时有子参数时
（`a` 与 `a.b` 并存）用 `allOf` 承载叶子约束；全部层级使用
`unevaluatedProperties: false`；根补 `$id`、`required: ["include"]` 与 include
子树。文件头 `description` 明确写出"仅用于 IDE 提示与结构校验，运行期校验以
`ConfigResolver` 为准"。

Reason:
- `unevaluatedProperties` 的 annotations 会沿 `allOf` 与子 schema 传播，
  因此 `camera: {width: 1920}` 与 `"camera.width": 1920` 两种写法都能通过，
  同时根级的未声明属性仍会被拦下；
- 不使用 `additionalProperties`：它不做跨 sibling 的 annotations 合并，
  嵌套映射在子 schema 里会被误判为未声明；
- 这份 schema 与运行期校验存在**已知且刻意**的差距（运行期还做类型宽化、
  环境变量层映射、跨字段约束），不假装等价，用 `description` 讲清楚。

Alternatives:
- 放弃 JSON Schema、只导出 JSON 形式的参数清单：IDE 完全没有提示能力；
- 只导出点分结构并标注"仅供 IDE"：仍会对合法配置文件标红，属于负资产。

Rejected:
- 让运行时也用这份 schema 校验：等于在 C++ 里重实现一份 JSON Schema 解释器，
  与 `ConfigResolver` 的语义（宽化、env 层、`include`）不可对齐。

## 已确认遗留
- 点分残写（YAML 里直接写 `"camera.width": 1920`）在根级会被判为未声明的
  `camera.width` 属性而报错；但 `camera: {"width": 1920}` 这类混排仍能通过。
  `ConfigResolver::flatten` 两者都接受——这是刻意的宽容，不是漏检。
- 树形 schema 体积约 11.8 KB（点分版远小），导出文件用于 IDE 时体积不是瓶颈。
## 2026-12-05 相机配置契约统一（B4）

Background: 同一份 conf 在 `docs/camera_config.md`、参数 schema 与 Hikvision 驱动三处
有五种互相矛盾的含义：像素格式三份清单（文档 12 种旧拼写 `bayer_rg8`、binder 只认
5 种、`types.hpp` 13 处枚举写成 `bayer_rgg8`）；`exposure_auto` 非 off 时文档说
「忽略 exposure_us」而驱动照样下发 `ExposureTime`；`frame_rate_hz` 与触发模式冲突时
文档承诺「忽略 + 一行日志」而实现是硬失败；驱动的 `kUnsupportedFormat` 分支在
core 层就被前置拒绝不可达；`camera.net_export` 被 schema 与 `supported_keys()` 声明
却没有任何代码消费它。

Decision:
- **像素格式以 `types.hpp` 为唯一事实来源**：新增 `kPixelFormatCount` 与
  `pixel_format_at()` 表；binder 的 `parse_pixel_format()` 与 schema 的
  `allowed_values` 都遍历该表并由 `to_string()` 反查，文本统一为四字符 CFAPattern
  拼写（`bayer_rgg8` / `bayer_grbg8` / `bayer_gbrg8` / `bayer_bggr8`）。
- **配置层只校验「属于枚举」，设备能力交给驱动**：`bind_camera_config()` 不再调用
  `is_supported_pixel_format()` 提前拒绝，Hikvision 的
  `apply_geometry() → kUnsupportedFormat` 分支因此可达；映射域与非映射域的边界由
  `PixelFormatMapMatchesSupportedSet`（遍历枚举表）钉住。
- **自动曝光不下发 `ExposureTime`**：`exposure_auto != off` 时只写 `ExposureAuto` 与
  自动上下限；切回 `off` 时写配置里的 `exposure_us`。文档、schema description 与
  驱动三方按此统一。`gain_db` 本轮保持原行为（不扩散改动面）。
- **`frame_rate_hz` 与触发模式互斥保持硬失败，改文档**：这是配置期
  `kInvalidArgument`，删掉文档里「忽略 + `kNotSupported` 级别日志」的承诺——驱动
  没有日志设施，且触发模式下写自由运行帧率本身就是配置矛盾。
- **`net_export` 补实现而不是删键**：`DeviceDescriptor::net_export` 由
  `mvs_api_real.cpp` 从 `MV_GIGE_DEVICE_INFO::nNetExport` 填充，`open()` 在**按 serial
  去重之前**按它过滤候选集，为空返回 `kDeviceNotFound`。

Reason:
- 三份手写格式清单是漂移的根源；把枚举表变成唯一表以后，「新增一种格式」只剩一处
  要改，且 core 与 hikvision 两侧各有一个遍历枚举表的测试同时报错；
- 文档里 `bayer_rg8` 这类拼写与枚举 `to_string()` 不符，用户按文档写 conf 会得到
  "unknown value"；统一到枚举拼写后文档、错误消息与代码三处同一字符串；
- 设备能力是驱动的事实，core 提前拒绝等于复制一份驱动映射表，正是 B4-1 要消灭的
  模式；放开后驱动的 `kUnsupportedFormat` 变成唯一的、可测的失败点；
- 自动曝光接管期间写 `ExposureTime` 只会让「配置说 5000、设备在做 3000」多出一个
  不可解释的状态；不写是唯一能自洽的口径。切回手动用配置值而不是设备当时的
  随机值，也让运行期改参可重放；
- 帧率互斥若不硬失败，现场会出现「配置写了 30 Hz、实际由触发决定」的静默分歧，
  而驱动侧没有任何日志通道可以承诺「提示一次」；文档向实现对齐比新增日志设施
  代价小且可测；
- `net_export` 是多网卡主机上唯一能表达「取流走哪个网口」的键，删键会让这个场景
  无解；而 SDK 已在枚举结构里给出 `nNetExport`，补实现的成本只是传递与一次过滤。

Consequences:
- 按旧文档写 `pixel_format: bayer_rg8` 的 conf 会在配置期报 "unknown value"（需改成
  `bayer_rgg8`）；这是有意的破坏性变更，已在 `docs/camera_config.md` §3.2 给出对照表。
- `mono10/mono12/bayer*10/bayer*12/rgb8/bgr8/yuv422` 从「配置期拒绝」变为「`open()` 时
  返回 `kUnsupportedFormat`」，错误码不变、发现时机从绑定推迟到打开；
- 触发模式 + `frame_rate_hz` 的 conf 的错误级别从「运行期忽略」变为「配置期
  `kInvalidArgument`」；
- `net_export` 显式配置时 USB3 相机不会命中（USB3 记录的 `nNetExport` 为 -1）；
- `camera.*` 键总数文档由 40 更正为 42（`live` 16 / `static` 26）。

Alternatives:
- 以文档的 12 种拼写为准、改枚举 `to_string()`：要动公共 HAL 头与两个驱动的映射，
  收益只是保留旧文档拼写；
- 让 binder 直接调用 `is_supported_pixel_format()` 并同时映射驱动域：等于把驱动
  能力写死在 core，仍在维护两份清单；
- 自动曝光保留「照样下发 ExposureTime」：需要在文档里解释一个设备会立刻覆盖的值；
- 帧率互斥改为「忽略 + 计数」：需要给驱动加日志设施，且现场更难排查；
- 删除 `camera.net_export` 键：多网卡场景无解。

Rejected:
- 引入日志依赖来表达「提示一次」——本仓不新增依赖，驱动侧也没有日志入口；
- 在 core 里维护 `mono10` 等格式的「可写/不可写」标志——设备差异应留在驱动；
- 顺手把 `gain_db` 也改成「自动增益下不下发」——本轮无实机数据支撑，改动面扩散。
## 2026-12-05 网络 helper：失败可逆、授权可溯、回包可信（B6 批次）

Context: 网络自举是相机/雷达上电后的第一步，失败时必须把系统还原到执行前，
且不能让一条畸形的 netlink 回包或一个卡死的子进程把整条启动链拖住。审计
（`.dsh-tmp/defect-checklist.md` B6）发现七处问题：回滚不完整且带顺序错误、
helper 只看 `geteuid()` 可被 sudo 绕过、polkit 免密规则无条件安装且只判组、
子进程管道死锁、netlink 不校验 pid/seq 且无超时、`prefix=0` 被接受、
桥 MTU 用错 nmcli 属性、自举退出码被压平。

Decision:
- **规划顺序以内核约束为准**：`set_mtu(网桥) → set_mtu(物理口) → set_slave`。
  `ip-link(8)` Bridge Caveats：enslave 时 slave 的 MTU 不得大于已有成员的
  MTU，否则 `ERANGE`。旧顺序在「新建桥默认 1500 + 要求巨帧」时必然失败。
- **回滚改为逆操作栈**，而不是「照计划反向跑一遍」：只有真正执行成功的动作
  才压入逆操作，失败时逆序弹出。对未执行动作调用撤销会制造新故障（例如对
  本来不存在于任何桥的端口执行 `clear_slave`）。
- **`NetBackend` 新增 `set_down` / `delete_bridge` 两个纯虚接口**，`LinkAction`
  新增 `previous_master`。这是破坏性接口变更：所有 `NetBackend` 实现方
  （netlink / NetworkManager / 测试桩）必须同步实现。替代方案「在 setup 层用
  `set_up`+`set_mtu` 拼出撤销」不可行——删桥与下链路没有等价组合。
- **`prefix = 0` 一律拒绝**：`0` 会生成 `0.0.0.0/0` 式地址，且
  `link_ready` 的 `prefix >= min_prefix` 对 0 恰好为真，等于「任何地址都算就绪」。
- **helper 的授权判据从 uid 改为 polkit 会话凭证**：`geteuid()==0` 无法区分
  pkexec 与 sudo，故要求 `POLKIT_ACTION_ID` + `POLKIT_ACTION_UID` 同时存在，
  并拒绝 `SUDO_UID` 与之共存。`--dry-run --allow-unprivileged-dry-run` 是唯一
  免授权路径（只读）。免密规则改为 CMake 选项 `DIESEL_INSTALL_POLKIT_RULE`
  **默认关闭**，开启时规则要求 `subject.local && subject.active`，远程会话
  仍需交互认证。
- **`ErrorCode` 新增 `kUnauthorized`**：授权失败与「内核拒绝」是不同的处置
  （前者换 pkexec，后者查配置），共用一个码会丢信息。
- **netlink 收包按报文校验长度**：`valid_message_length()` 对批内每条报文
  （不只 seq 匹配的）检查 `nlmsg_len`、`NLMSG_ERROR` 载荷、`rtattr` 链，
  畸形报文明确报 `kInternal`，不再退化成 2 s 超时。
  不接受的做法：只看 seq —— 畸形报文会让游标按伪造长度前进，后续报文全部错位。
- **子进程收流与回收分离**：先 `poll` 并发读两路直到 EOF/超时，再 `waitpid` 循环，
  超时 `SIGKILL`。旧实现「先读 stdout 读完再读 stderr」在任一管道超过 64 KiB
  时互等死锁。
- **helper 退出码按语义映射**（1→`kInvalidArgument`、2→`kPermissionDenied`、
  3→`kInternal`、4→`kNotSupported`），权威清单写在
  `docs/net_bootstrap.md` §4.1。退出码原样留在 message 里，判定只用 code。

Alternatives:
- 回滚时二次探测拓扑拿旧值（多一次特权 I/O，且探测失败会让回滚完全停摆）
- 保留 `geteuid()` 并在文档里说明「请勿 sudo」（无法约束行为，属于文档级防线）
- 免密规则继续无条件安装（任何 diesel 组成员在任何会话免密，风险不可接受）

Reason: 这三条共同服务于同一个目标——失败必须**可逆、可溯、可诊断**。回滚
不完整会把一次失败放大成「桥留着但口挂错了」；授权口径不清会把提权面留在
sudo 路径上；回包不校验会把内核侧的错误变成一句无从排查的超时。

验证: 见 `docs/net_bootstrap.md` §6 与各分支 commit 正文；本批新增
`test/net/{netlink_wire,rollback,process,polkit}_test.cpp`，
全量 `ctest -j8` 通过。无硬件、无真实网卡的破坏性实验：所有危险路径都用
mock 后端、假 ProcessRunner、伪造 netlink 报文、bwrap 模拟 root 完成。

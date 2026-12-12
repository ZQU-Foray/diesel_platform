# 设备网络自举与参数注入

本机的雷达与 GigE 相机链路经常要在比赛现场重配：物理口挂桥、主机地址、
NetworkManager 凭据、巨帧 MTU、设备 IP 与主机端口。手工 `ip link` + `sudo`
既慢又容易忘，且 NetworkManager 会把私下的 slave 关系拆掉。本模块把这段流程
收敛成 **只读探测 → 幂等规划 → 授权执行 → 回滚** 四步，供
`diesel-net-helper`、`diesel_lidar_up` 与 `diesel_hikvision_up` 复用。

## 1. 分层

| 层 | 头文件 | 职责 |
|---|---|---|
| 类型 | `include/diesel/platform/net/net_types.hpp` | `Ipv4`、`InterfaceInfo`（含 `mtu`）、`Topology`、只读 `probe_topology()` |
| 进程 | `include/diesel/platform/net/process.hpp` | `ProcessRunner` 抽象 + `ExecProcessRunner`（不经过 shell） |
| 后端 | `include/diesel/platform/net/backend.hpp` | `NetBackend`：ensure_bridge / set_slave / set_up / set_mtu / add_ipv4 / remove_ipv4 |
| NM | `nm_backend.hpp` | `nmcli` 实现；slave profile 命名 `diesel-<iface>-slave` |
| netlink | `netlink_backend.hpp` | rtnetlink 实现，无 NM 时回退 |
| 规划 | `setup.hpp` | `plan_link()` 纯函数 + `ensure_link()` 执行/回滚 + `select_backend()` |
| 编排 | `bootstrap.hpp` | `bootstrap_link()`：探拓扑 → 判就绪 → 非 root 走 pkexec → 调 helper |

`probe_topology()` 只在 sysfs 上读，不调用 `nmcli`，因此
`Topology::network_manager_present` 默认是 `false`，由 `select_backend()`
探测后回填；只调探测的消费方不要拿这个标志判断「有没有 NM」。

## 2. 幂等与回滚

- `link_ready(topology, iface, bridge, host_ip=nullopt, min_prefix=16,
  min_mtu=nullopt)` 纯函数判定「已挂桥 + master up + 有载波 + MTU 达标 +
  主机 IP 在位」；`host_ip` 留空只校验链路，`diesel_hikvision_up` 在地址由
  `plan_host_address()` 推导前先用它判断是否需要授权；
- `plan_link(intent, topology)` 只读拓扑，输出动作序列
  `ensure_bridge → set_up(网桥) → set_mtu(网桥) → set_mtu(物理口) → set_slave
  → remove_ipv4 → add_ipv4`，已就绪的步骤自动省略；
  **网桥的 MTU 必须排在最前**：`ip-link(8)` 的 Bridge Caveats 规定 enslave 时
  新 slave 的 MTU 不得大于已有成员的 MTU，否则内核返回 `ERANGE`。旧顺序
  （先 `set_slave` 再调 MTU）在「桥是新建的、默认 1500」且要求巨帧 9014 时
  必然失败；
- `plan_link` 拒绝 `prefix == 0`（`kInvalidArgument`）：`0` 会生成
  `0.0.0.0/0` 式地址，且 `link_ready` 的 `prefix >= min_prefix` 判定恒真，
  等于「任何地址都算就绪」；合法范围 1–32；
- 物理口已属于另一个网桥时 `plan_link` 返回 `kInvalidArgument`，错误信息给出
  两个桥名与迁移提示；只有 `NetIntent::allow_reassign_master = true`
  （CLI `--allow-reassign-master`）才放行，避免把雷达口从 `br-lidar` 静默抢走；
- `ensure_link(..., dry_run=true)` 只打印计划，不碰后端；
- MTU 设置失败只记 `warnings`（期望值、实际值、接口名）并继续，不进回滚：
  1500 下 GigE 720×540@125 Hz 实测可跑，9014 是推荐值；
- 其余任一步失败按**逆操作栈**回滚：每成功执行一个动作就把它的逆动作压栈
  （`ensure_bridge → delete_bridge`、`set_slave → set_slave(原主桥)` 或
  `clear_slave`、`set_up → set_down`（仅当快照里原本是 down）、
  `set_mtu → set_mtu(快照旧值)`、`add_ipv4 → remove_ipv4`、
  `remove_ipv4 → add_ipv4`），失败时**逆序**逐项撤销；
  旧实现对未执行的动作也会调用撤销、且只覆盖 3 种操作，桥/MTU/链路状态泄漏；
- 快照里查不到旧 MTU（例如本轮刚建的桥）时该步登记为「无法完整撤销」并记
  `warnings`，不臆造一个 1500 去设；回滚失败同样记 `warnings` 而非吞掉；
- 同一份 intent 可重放：回滚撤干净后重跑，动作序列与首次逐项一致
  （`RollbackStackTest.RollbackIsIdempotentWhenReplayed`）；
- 所有后端接口都要求幂等：重复执行不产生副作用、不报错；`delete_bridge`
  与 `set_down` 在目标已不存在时返回成功（NetworkManager 后端找不到连接即幂等）。

## 3. 特权边界

- 不写 setuid 程序；root 权限只来自 polkit/pkexec；
- `diesel-net-helper` 安装到 `<prefix>/libexec/diesel_platform_core/`（默认前缀下
  即 `/usr/libexec/diesel_platform_core/`）。该目录名只在 core 的
  `CMakeLists.txt` 定义一次，core 的包配置导出变量 `DIESEL_PLATFORM_NET_HELPER`
  给出绝对路径，`diesel_lidar_up` / `diesel_hikvision_up` 在编译期从它派生默认值；
  参数只有
  iface/bridge/host-ip/prefix/mtu/allow-reassign-master，名字走白名单
  （`[A-Za-z0-9_.-]`、≤15 字符），IP 走 `Ipv4::parse`，MTU 限制 576–65535
  （576 = RFC 791 最小重组缓冲区，65535 = 16 位上限）；
- polkit 动作 `org.diesel.netconfig.bootstrap` 用 `exec.path` 注解把 pkexec
  限定到该 helper 一个程序；
- **helper 只认 polkit 授权，不认 uid 0**：`geteuid() == 0` 仅说明进程是 root，
  而 `sudo diesel-net-helper ...` 同样能让任意用户在 root 下跑 helper。因此
  helper 要求环境里同时存在 `POLKIT_ACTION_ID`（必须等于本动作）与
  `POLKIT_ACTION_UID`（调用者 uid）——这两项由 pkexec 与 polkitd 在校验通过后
  注入，`sudo` 不会注入，绕过路径因此被堵死；检测到 `SUDO_UID` 与
  `POLKIT_ACTION_UID` 同时存在时直接拒绝（pkexec 之上不该再套 sudo）；
- `--dry-run` 只读不写，允许用 `--allow-unprivileged-dry-run` 免授权预演，
  其余组合仍需 polkit 授权；
- 免密规则 `data/polkit/60-diesel-netconfig.rules` **默认不安装**，需
  `-DDIESEL_INSTALL_POLKIT_RULE=ON` 显式开启；规则同时要求
  `subject.local && subject.active && subject.isInGroup("diesel")`——本地
  （非远程会话）且会话处于活跃状态才免密，远程 SSH 会话即便属于 diesel 组也
  必须交互认证；
- 物理口必须是以太网口、不能是网桥本身；无线口只给 warning 不静默配置。

## 4. CLI

```bash
# 只做自举（幂等，可反复跑）
pkexec /usr/libexec/diesel_platform_core/diesel-net-helper \
    --iface enp0s31f6 --bridge br-lidar --host-ip 192.168.1.51

# 雷达：链路已就绪则跳过自举，否则自动经 pkexec 调 helper
diesel_lidar_up --iface enp0s31f6 --bridge br-lidar --host-ip 192.168.1.51 \
               --lidar-ip 192.168.1.195 --frames 3

# 相机：自动规划主机地址（相机是 LLA 就用 169.254/16）、挂 br-camera、设巨帧
diesel_hikvision_up --iface enp0s13f0u1 --bridge br-camera --frames 3

# 相机：固定地址 + 显式 MTU + 允许把口从旧桥迁过来
diesel_hikvision_up --iface enp0s13f0u1 --host-ip 169.254.114.1 --mtu 9014 \
                   --allow-reassign-master --serial <SN>

# 只 preview 网络计划（不启动驱动、不写系统）
diesel_lidar_up --iface enp0s31f6 --bridge br-lidar --host-ip 192.168.1.51 --dry-run
diesel_hikvision_up --iface enp0s13f0u1 --dry-run

# 退出码：lidar_up 5=网络，2/3/4=驱动，6=没读到帧；
#         hikvision_up 3=环境/网络，4=没挑到相机，5=打开失败，6=没取到帧
```

### 4.1 helper 退出码 → `ErrorCode`（权威清单）

上层只能看到 `error().code`，**不得**再解析 message 文本。改动 helper 的退出
码时必须同步本表与 `src/net/bootstrap.cpp::helper_exit_code()`，并补
`test/net/bootstrap_test.cpp` 的用例。

| helper 退出码 | 含义 | 映射 `ErrorCode` | 上层建议动作 |
|---|---|---|---|
| 0 | 成功 | —（不进错误分支） | 继续取流 |
| 1 | 命令行参数错误（缺参、IP/前缀/MTU 越界、未知参数） | `kInvalidArgument` | 修命令行，不重试 |
| 2 | 未获得 polkit 授权（非 root、环境变量缺失、sudo 套壳） | `kPermissionDenied` | 改用 `pkexec` 重跑并提示用户授权 |
| 3 | 执行失败（探测/规划/后端调用失败、回滚告警） | `kInternal` | 允许重试；仍失败则查 `warnings` |
| 4 | 环境不支持（非以太网口、NetworkManager 不可用等） | `kNotSupported` | 换后端或换口，不重试 |
| 其他（如 127） | 程序不存在/被信号杀死等 | `kInternal` | 查 `--helper` 路径 |

> 退出码原样保留在 `Error::message`（`网络自举退出码 N（可用 --helper 指定路径）`）
> 里，便于日志排查；判定分支只许看 `code`。

## 5. 与驱动、工具的关系

- `diesel_livox_dump` 只负责取流（PCD/PPM/`--stream`），不碰网络；
- `diesel_livox_config` 通过 `detail::LivoxApi` 下发雷达参数
  （IP / 安装姿态 / 主机端口 / PPS），写后 `query_internal_info` 读回校验；
- `diesel_hikvision_up` 在 GigE 下先自举 `br-camera`、再枚举/选设备/取帧；
  相机保持链路本地地址（LLA）时按 RFC 3927 规划 `169.254.x/16`；
- `diesel_hikvision_up --transport usb3` 走原生 U3V 控制通道，不再经过网桥：
  枚举 → open → ABRM（打印 model/serial）→ GenCP 1.1 → manifest/GenICam 节点读写；
  加 `--probe` 时还会调用 `start()`，把「GVSP 取流未实现」的 S4 边界打印成可观察的
  退出路径（`kNotSupported`，状态不进入 streaming），不需要 MVS SDK；
  设 `DIESEL_HIKVISION_USB3_BACKEND=mvs` 可临时切回 MVS 后端；
- 网络自举失败时工具给出明确退出码，不静默继续。

## 6. 测试

- `test/net/net_types_test.cpp`：IPv4 解析/同网段、`Topology::find`；
- `test/net/probe_test.cpp`：临时 sysfs 树 + `getifaddrs` 真实读取，含 MTU
  缺失/非法回退 0；
- `test/net/setup_test.cpp`：计划顺序、幂等、dry-run、失败回滚、MTU 动作与
  软失败、跨桥拒绝/放行、`link_ready` 的 MTU 与空地址分支；
- `test/net/nm_backend_test.cpp`：`FakeRunner` 断言 `nmcli` 命令行
  （网桥用 `bridge.mtu`，物理口用 `802-3-ethernet.mtu`）；
- `test/net/netlink_wire_test.cpp`：seq 过滤、errno 映射、分批收流、超时，以及
  三类畸形回包（长度越界、类型与长度不匹配、属性链越界/踩边界/`rta_len=0`）
  与两个正例（合法属性链、一批多报文）；
- `test/net/rollback_test.cpp`：执行顺序、逆操作栈回滚、抢桥还原、回滚失败
  不致命、MTU 降级、`prefix=0` 拒绝、重放幂等、NM 后端撤销能力；
- `test/net/process_test.cpp`：stdout/stderr 并发收流（200 KB 反向巨量输出）、
  退出码透传、超时 SIGKILL；
- `test/net/polkit_test.cpp`：helper 授权环境判定（缺变量、动作 id 不符、
  sudo 套壳、免授权预演）；
- `test/net/bootstrap_test.cpp`：就绪跳过、helper argv 顺序、非 0 退出码按
  §4.1 映射、dry-run 与 `--allow-reassign-master`；
- 驱动侧 `test/livox/livox_control_test.cpp`：重试、读回校验、不可用不重试；
- 驱动侧 `test/hikvision/camera_bootstrap_test.cpp`：LLA/同网段地址规划。

## 7. HIL 清单

1. 雷达上电，`ethtool enp0s31f6` 显示 `Link detected: yes`、`Speed: 100Mb/s`；
2. `pkexec ... diesel-net-helper --iface enp0s31f6 --bridge br-lidar --host-ip <IP>`；
3. `ip -brief addr show br-lidar` 为 `UP + LOWER_UP`；
4. `diesel_livox_dump --host-ip <IP> --lidar-ip <雷达IP> --stream --frames 0` 看到点；
5. 改雷达参数前先 `diesel_livox_config --dry-run` 读回，确认 IP 再下发；
6. 相机上电，`ethtool enp0s13f0u1` 显示 `Link detected: yes`、`Speed: 1000Mb/s`；
7. `diesel_hikvision_up --iface enp0s13f0u1 --frames 3` 无需手工配网即出帧；
8. `ip -brief addr show br-camera` 为 `UP + LOWER_UP`、MTU 9014、地址在
   `169.254/16` 或相机同网段；`ip -brief link show enp0s13f0u1` 的 master 为
   `br-camera`。

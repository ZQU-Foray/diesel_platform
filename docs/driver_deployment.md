# 驱动部署

> 适用：`diesel_platform_driver_livox`（已落地）· `diesel_platform_driver_hikvision`（已落地）
> 平台：Linux（x86_64 / aarch64）· CMake ≥ 3.16 · C++17

## 1. Livox SDK2

### 1.1 依赖来源

- **不 fork、不 submodule、不 FetchContent**；
- 版本 **v1.3.1**，commit `f5d9375f84efe2b15bc0a052d3e18482ed13adf4`；
- 在 `diesel_ws/.repos` 中 pin 到 `third_party/livox_sdk2`（`src/` 之外）；
- 源码由 vcstool 拉取，不进仓库；构建安装由 `diesel_ws/scripts` 完成；
- 只有必须修改上游时才 fork `Livox-SDK2-foray-fork` 并记录 patch。

### 1.2 开发机：拉取与构建

```bash
cd diesel_ws
source scripts/env.sh
scripts/import_repos.sh          # 拉取 third_party/livox_sdk2
scripts/build_livox_sdk2.sh      # 构建并安装到本地前缀
```

默认前缀：`~/.cache/diesel-platform-prefix/livox-sdk2`。

脚本等价的 CMake 参数（v1.3.1 的兼容处理）：

```bash
cmake -S third_party/livox_sdk2 -B ~/.cache/diesel-build/livox-sdk2 \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="$HOME/.cache/diesel-platform-prefix/livox-sdk2" \
      -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
      -DCMAKE_CXX_FLAGS="-include cstdint"
cmake --build ~/.cache/diesel-build/livox-sdk2 -j"$(nproc)"
cmake --install ~/.cache/diesel-build/livox-sdk2
```

安装后：

```text
<prefix>/include/livox_lidar_api.h
<prefix>/include/livox_lidar_def.h
<prefix>/lib/liblivox_lidar_sdk_shared.so
```

> SDK2 没有 CMake package config；驱动用随包安装的
> `FindLivoxSDK2.cmake` 暴露 `LivoxSDK2::shared`。

### 1.3 驱动 provider

| provider | 用途 | 搜索方式 |
|---|---|---|
| `SYSTEM`（默认） | 系统安装或 `CMAKE_PREFIX_PATH` | 默认路径 + 前缀，支持 `lib`/`lib64`/multiarch |
| `PREBUILT` | 开发机/实机私有前缀 | 必须有 `LIVOX_SDK2_ROOT`，且头/库必须位于该前缀下 |

```bash
# 开发机真实后端
cmake -S src/diesel_platform_driver_livox -B ~/.cache/diesel-platform-build/livox-on \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH="$HOME/.cache/diesel-platform-prefix" \
      -DDIESEL_BUILD_DRIVER_LIVOX=ON \
      -DDIESEL_LIVOX_SDK_PROVIDER=PREBUILT \
      -DLIVOX_SDK2_ROOT="$HOME/.cache/diesel-platform-prefix/livox-sdk2"
cmake --build ~/.cache/diesel-platform-build/livox-on -j"$(nproc)"
ctest --test-dir ~/.cache/diesel-platform-build/livox-on --output-on-failure
```

- ON 时找不到 SDK：`FATAL_ERROR`，不静默退回 stub；
- 只接受 `liblivox_lidar_sdk_shared.so`；找到静态库直接失败；
- OFF 时仍构建库与工厂，`open()` 返回 `kSdkUnavailable`；此时安装出的包在
  **没有任何 Livox SDK 的机器上也能直接 `find_package(diesel_platform_driver_livox)`**
  （包配置按 `DIESEL_DRIVER_LIVOX_HAS_SDK` × 库类型决定是否 `find_dependency(LivoxSDK2)`，
  不带 SDK 的构建不会去查找它）；
- 安装后的 target 导出 `DIESEL_DRIVER_LIVOX_HAS_SDK=0/1`，下游用
  `#if DIESEL_DRIVER_LIVOX_HAS_SDK`（不能 `#ifdef`）；
- 构建期链接了 SDK 的**静态**驱动库，下游链接时需在自身构建中设置
  `LIVOX_SDK2_ROOT`，或把 SDK 前缀加入 `CMAKE_PREFIX_PATH`；包 Config 会用
  `find_dependency(LivoxSDK2)` 重新定位（链接了 SDK 的动态库构建只做 QUIET 探测并
  提示，不阻断配置）。

### 1.4 实机部署

- 镜像构建时从 `.repos` pin 的 commit 构建 SDK，安装到
  **`/opt/diesel/livox-sdk2`**；
- 镜像只保留安装产物，不保留 SDK 源码/构建目录；
- 运行时库路径二选一：

```bash
# 系统级
echo "/opt/diesel/livox-sdk2/lib" | sudo tee /etc/ld.so.conf.d/diesel-livox-sdk2.conf
sudo ldconfig

# 会话级
export LD_LIBRARY_PATH=/opt/diesel/livox-sdk2/lib:$LD_LIBRARY_PATH
```

构建：

```bash
DIESEL_LIVOX_SDK2_PREFIX=/opt/diesel/livox-sdk2 source diesel_ws/scripts/env.sh
DIESEL_LIVOX_SDK=ON diesel_ws/scripts/colcon_build.sh
```

或直接传 colcon 参数：

```bash
colcon build --base-paths src --symlink-install \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DDIESEL_BUILD_DRIVER_LIVOX=ON \
    -DDIESEL_LIVOX_SDK_PROVIDER=PREBUILT \
    -DLIVOX_SDK2_ROOT=/opt/diesel/livox-sdk2
```

验证：

```bash
ldconfig -p | grep livox_lidar_sdk_shared
# 最终库为共享库时：
ldd install/diesel_platform_driver_livox/lib/libdiesel_platform_driver_livox.so | grep livox
# 最终库为静态库时，对实际可执行文件执行 ldd
```

## 2. 网络

### 2.1 地址规划

| 设备 | 示例 |
|---|---|
| 主机（有线网卡 / 网桥） | `192.168.1.51/24` |
| Livox Mid-360 / Mid-360s | `192.168.1.1xx`（默认由序列号决定） |
| GigE 相机（保持 LLA） | `169.254.x.x`，主机在 `169.254/16` 内取一个地址 |
| GigE 相机（固定地址） | 相机同网段，主机取同 `/24` 的 `.1` 或 `.254` |
| 子网掩码 | 雷达 `255.255.255.0`；相机 LLA `255.255.0.0` |
| 网关 | 不需要 |

相机与雷达**不同桥**：雷达走 `br-lidar`，相机独占 `br-camera`。GigE 相机默认
用链路本地地址（RFC 3927），一条 `/16` 地址即可覆盖整段；固定 IP 时只用
`--host-ip` 显式指定，代码不猜网关。

### 2.2 网桥（推荐用 `diesel-net-helper` 一键自举）

本机使用 `br-lidar` 承载雷达网段。不要手工 `ip link`——NetworkManager 会在几秒内
把私下的 slave 关系拆掉；正确做法是让 helper 通过 NM 创建 `diesel-<iface>-slave`
profile（掉电重启也保留）：

```bash
# 一次性安装 polkit 动作后，普通用户即可授权执行（见 §2.2.1）
# 路径为默认前缀（/usr）下的安装位置；自定义前缀替换 /usr 即可。
pkexec /usr/libexec/diesel_platform_core/diesel-net-helper \
    --iface enp0s31f6 --bridge br-lidar --host-ip 192.168.1.51
ip -brief addr show br-lidar      # 期望 UP + LOWER_UP + 192.168.1.51/24
```

helper 的目录名只由 `diesel_platform_core` 定义一次（`<prefix>/libexec/diesel_platform_core/`），
`diesel_lidar_up` / `diesel_hikvision_up` 编译期从 core 包导出的
`DIESEL_PLATFORM_NET_HELPER` 取默认路径，因此安装前缀变化时不需要手工改驱动。

helper 输出 `applied:` 行说明实际改了什么，`warning:` 行给出「没有载波」等提示；
失败会自动回滚已做的步骤，退出码：0 成功 / 1 用法 / 2 权限 / 3 配置失败 / 4 环境不支持。

巨帧：GigE 相机建议 `--mtu 9014`（物理口与网桥一起设）。Linux 要求 slave 的
MTU 不小于 master，helper 会先设物理口再设网桥；失败只 warning 不阻断，
因为 720×540@125 Hz 在 1500 下实测可跑。

桥隔离：物理口已属于另一个桥时 helper 默认拒绝——两个桥同时被抢会让另一台
设备无声掉线。确认要迁移才加 `--allow-reassign-master`：

```bash
# 例：把相机口从旧桥迁到 br-camera（会先从旧桥摘下）
pkexec /usr/libexec/diesel_platform_core/diesel-net-helper \
    --iface enp0s13f0u1 --bridge br-camera --host-ip 169.254.114.1 \
    --mtu 9014 --allow-reassign-master
```

#### 2.2.1 polkit 授权

安装（`cmake --install` 已包含）会放置：

| 文件 | 作用 |
|---|---|
| `/usr/share/polkit-1/actions/org.diesel.netconfig.policy` | 只放行 helper 一个程序 |
| `/usr/share/polkit-1/rules.d/60-diesel-netconfig.rules` | 可选：`diesel` 组成员免密 |

把操作手加入 `diesel` 组即可无人值守；不加组时每次弹一次图形授权。

#### 2.2.2 没有 NetworkManager 的环境

`select_backend()` 会自动回退到 rtnetlink（`NetBackend` 的另一种实现），
helper 仍可工作；此时 `applied:` 走内核 netlink，不会创建 NM profile。

- Mid-360 为 100BASE-TX，`ethtool` 应显示 `Speed: 100Mb/s`；
- 确认 `host_ip` 与雷达同网段，且确实配置在本机网卡上；
- 放通 UDP 56100–56500（本驱动默认端口段）；
- 多雷达时保持同一 host 配置，SDK 按 handle（雷达 IP）路由。

### 2.3 设备类型与数据链路

- SDK JSON 必须包含对应设备段：
  - **`"MID360"`** → Mid-360（dev_type 9）；
  - **`"Mid360s"`** → Mid-360s（dev_type 35，大小写敏感）；
  - 驱动自动生成时会同时写入两段。
- 默认使用**单播**：雷达发到 `host_ip:56301`（点云）与 `host_ip:56401`（IMU）；
  不需要 IGMP 或网桥组播配置。
- 如使用自定义 JSON 的 `multicast_ip`（组播）：

  ```bash
  echo 0 | sudo tee /sys/class/net/br-lidar/bridge/multicast_snooping
  ip maddr show br-lidar | grep 224.1.1.5
  ```

- 非重复扫描下 `frame_cnt` 无效；驱动用 `frame_duration_ms`（默认 100 ms）
  切帧。需要 10 Hz 时保持 100，5 Hz 可设 200。

### 2.4 一键起雷达（编排）

网络与驱动都有各自的工具，实战时用一条命令串起来：

```bash
diesel_lidar_up --iface enp0s31f6 --bridge br-lidar --host-ip 192.168.1.51 \
               --lidar-ip 192.168.1.195 --frames 3
```

- 链路未就绪时自动经 `pkexec` 调 `diesel-net-helper`（不要求操作手记命令）；
- 就绪后创建驱动、打开、`start()`，读 `--frames` 帧并打印
  `seq/points/dropped/sync` 与统计；
- 加 `--dry-run` 只经 helper 打印 `planned:` 计划并跳过驱动，适合现场先看会改什么；
- 退出码：0 成功 / 1 用法 / 2 驱动创建 / 3 open / 4 start / 5 网络自举 / 6 没读到帧；
- 要点云落盘或流式输出，继续用 `diesel_livox_dump`。

### 2.5 发现与验证

```bash
ping 192.168.1.255          # 广播探测
ip neigh show dev br-lidar  # 查看 ARP
```

驱动日志/统计中 `packets_received` 持续增长即说明数据到达；
`frames_received` 增长说明时间切帧正常。

## 3. 时间同步

### 3.1 首期：PPS

- Mid-360 M12 连接器 **pin 8** 接受 3.3 V TTL 1PPS；
- 1 Hz，高电平 20–200 ms；
- 与相机触发共用同一晶振/定时器分频，避免累积漂移；
- 必须共地。

`time_type` 为 3/4 时 HAL 标记 `kPps`，**不保证 Unix 纪元**，
`base_time` 保持为零；需要绝对时间时由同步板提供纪元或改用 PTP。

### 3.2 PTP

```bash
sudo ptp4l -i br-lidar -l 6 -m
sudo phc2sys -c br-lidar -s CLOCK_REALTIME -O 0
ethtool -T br-lidar        # 确认硬件时间戳能力
```

PTP 同步后 `time_type=1`，HAL 标记 `kPtp`，`base_time` 可直接作为绝对时间。

### 3.3 不做的事

- 驱动不调用主机时钟替换设备时间；
- NoSync 时不用主机时间伪造 `base_time`；
- 不在 HAL 内做跨传感器时间对齐。

## 4. Hikvision MVS

驱动已落地（`diesel_platform_driver_hikvision`，2026-10-24）。

SDK 来源是组织私有仓 [`ZQU-Foray/mvs-sdk`](https://github.com/ZQU-Foray/mvs-sdk)
（SDK V4.8.0.3，`MV_CC_GetSDKVersion()` = `0x04080003`，**只提供 x86-64 主库**）：

```bash
# 1. 元仓拉取 + 安装到私有前缀（不使用分支，按 commit pin）
diesel_ws/scripts/import_repos.sh
diesel_ws/scripts/install_mvs_sdk.sh --package <海康官方包>

# 2. 或在已有 SDK 的机器上直接指向 /opt/MVS
cmake -S . -B build -DDIESEL_BUILD_DRIVER_HIKVISION=ON -DDIESEL_MVS_ROOT=/opt/MVS
```

要点：

- **主库只有 x86-64**：`lib/amd64/libMvCameraControl.so`；arm64 机器不支持，
  `find_package(MVS)` 会直接 `FATAL_ERROR`；
- **传输层插件不入库**：`libMvUsb3vTL.so` / `libMVGigEVisionSDK.so` 等必须由
  `scripts/install-plugins.sh --package <海康官方包> --prefix <p>` 补齐，
  缺失时表现为**枚举正常但打不开设备 / 取不到帧**（`MV_E_LOAD_LIBRARY`）；
- 客户端工具与 GigE 侧配置仍来自官方安装包；`/opt/MVS` 之外的前缀需要自己保证
  `libMvCameraControl.so` 与插件在同一目录（驱动按短名 `dlopen`）；
- **USB3 Vision 的 udev 权限不再托付给 MVS**：本仓自带
  `data/udev/99-diesel-usb3vision.rules`（`idVendor=2bdf`、`MODE="0660"`、
  `GROUP="plugdev"`），只放宽权限位与属组，不写 `OWNER`/`SYMLINK`/`ENV`，
  也不按 serial 收窄，因此不会把 MVS 规则已匹配的设备改成别的归属；
  `cmake --install` 后文件位于
  `<prefix>/share/diesel/udev/99-diesel-usb3vision.rules`，离线部署两步：

  ```bash
  # 1) 安装规则（源码树里也有同一份：data/udev/99-diesel-usb3vision.rules）
  sudo install -m 644 <prefix>/share/diesel/udev/99-diesel-usb3vision.rules \
      /etc/udev/rules.d/99-diesel-usb3vision.rules
  # 2) 重载并触发；缺这步已插入的相机不会改变权限
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```

  没有 MVS 安装包的机器同样只需上面两步（原生 USB3 Vision 后端不需要 MVS）。
  与 MVS 共存：官方安装包在部分机器上已装 `99-hikrobot-usb3.rules`（同为
  `idVendor=2bdf`、0660/plugdev）；udev 对同一设备按「后匹配的 `MODE`/`GROUP`
  生效」，本仓 `99-diesel-usb3vision.rules` 按文件名排序在官方规则之前，
  最终仍取官方的同值，节点保持 `root:plugdev` `0660`，不会收紧或改写归属；
  节点名仍是 `/dev/bus/usb/BBB/DDD`，MVS 与 libusb 两套后端可并存。已装 MVS
  规则且普通用户能打开相机的机器，本仓规则可以只留一份不装；权限仍不足时
  驱动侧 `usb3_permissions` 会给出含规则文件名、上述两条命令与当前权限位的
  修复提示；
- **规则路径的两个变量**：`DIESEL_USB3_UDEV_RULE_DIR` 是配置期写入的编译宏
  （`CMAKE_INSTALL_FULL_DATADIR/diesel/udev`，随 `-DCMAKE_INSTALL_PREFIX` 变化），
  决定提示里展示的安装目录；运行时 `DIESEL_USB3_UDEV_RULE=<绝对路径>` 可覆盖
  「规则文件在哪」的判定（只接受可读文件；未设置或不可读时依次回退到编译期
  目录、源码树 `data/udev/`、`/usr/share/diesel/udev/`、`/usr/local/share/diesel/udev/`）；
- GigE：巨帧 MTU ≥ 9014；`camera.packet_size = 0` 时驱动调
  `MV_CC_GetOptimalPacketSize` 自动取值，也可用 `camera.inter_packet_delay_us`
  显式给 `GevSCPD`；
- **主机双地址会导致同一相机被枚举两次**（实测 `169.254.114.1/16` 与
  `192.168.1.51/24` 并存时 `nDeviceNum=2`）：驱动按 serial 去重，不必手动删地址；
- USB3 硬件触发接 6-pin P7：pin 2 `OPTO_IN+`、pin 5 `OPTO_GND`（5–24 V）；
- 验证：`DIESEL_HIKVISION_BUILD_TOOLS=ON` 后跑
  `diesel_hikvision_dump <serial> --frames 200`，看「收/交付/丢弃/超时/SDK 错误」；
- 一键自举：`diesel_hikvision_up --iface enp0s13f0u1 --bridge br-camera --frames 3`
  自动完成挂桥 → 主机地址（LLA 推导）→ 巨帧 MTU → 枚举 → 取帧；相机已是
  `br-camera` slave 且地址在位时跳过网络步骤（`--dry-run` 只打印计划）；
- USB3 Vision 控制通道已由 PR #33 落地（原生实现，不需要 MVS）：
  `DIESEL_HIKVISION_NATIVE_USB3` 默认 `AUTO`，**只看 libusb-1.0 是否被 pkg-config
  找到**（与 MVS SDK 开关无关）——找到即 ON，否则 OFF 并打印提示；显式 `=ON`
  但缺 libusb 时 configure 直接 `FATAL_ERROR`。构建依赖：`zlib1g-dev`
  （无条件，缺了 configure 失败）与 `libusb-1.0-0-dev`；原生通道用 pkg-config
  探测 `libusb-1.0.pc`（libusb 的 autotools 安装产物），只有 CMake 而没有
  pkg-config 的环境看不到它，AUTO 会退回 OFF；
- `diesel_hikvision_up --transport usb3 --probe` 走 ABRM → GenCP 1.1 → manifest →
  GenICam 节点，打印设备信息与控制通道状态后退出；`start()` 仍返回 `kNotSupported`
  （GVSP 取流属 S4/S5，单开 PR）。USB3 相机不经过网桥；
- 运行时回退：`DIESEL_HIKVISION_USB3_BACKEND=mvs` 让 USB3 交回 MVS 后端（默认不
  设置 = 原生接管；值大小写不敏感），用于现场对照或 MVS 侧临时接管。

## 5. 部署检查清单

- [ ] Livox SDK2 v1.3.1 已安装，`ldd` 能找到 `liblivox_lidar_sdk_shared.so`
- [ ] 主机网卡与雷达同网段，`host_ip` 在本机
- [ ] UDP 56100–56500 未被防火墙拦截
- [ ] JSON 包含设备类型段：`MID360`（9）或 `Mid360s`（35）
- [ ] `frame_duration_ms` 与目标帧率匹配（10 Hz = 100）
- [ ] PPS 电平/极性正确，共地
- [ ] 驱动 `ctest` 全绿（无 SDK 环境用 stub）
- [ ] 30 分钟长跑：RSS/FD/句柄平稳，`packets_dropped` 可解释

Hikvision：

- [ ] `diesel_hikvision_dump <serial> --frames 200` 丢包/超时/SDK 错误均为 0
- [ ] `ldd` 看 core 测试不出现 `libMvCameraControl`（mock 分支隔离生效）
- [ ] 曝光/增益下发后帧内回报与给定值一致（`--exposure-us` / `--gain-db`）
- [ ] 软触发模式逐帧出图（`--trigger-software`）
- [ ] 拔插恢复：异常回调 → `kError` → `recover()` 能重新取流
- [ ] `diesel_hikvision_up --iface <口> --frames 3` 无手工配网即出帧
- [ ] `ip -brief addr show br-camera` 的 MTU 为 9014（或 warning 给出实际值）
- [ ] 相机口与雷达口分属 `br-camera` / `br-lidar`，互不抢 slave
- [ ] USB3：`99-diesel-usb3vision.rules` 已装进 `/etc/udev/rules.d/`（或 MVS 规则已覆盖），`ls -l /dev/bus/usb/*/*` 里相机节点为 `0660` 且属组 `plugdev`
- [ ] 当前用户在 `plugdev` 组（`id -nG | grep -qw plugdev`），不开 `sudo` 就能打开 USB3 相机


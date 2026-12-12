# 目录结构说明

## 布局规则

本仓根目录即 colcon 工作空间根，**源码包全部位于 `src/`**；仓根只保留文档五件套、
`docs/`、`.github/` 与构建产物目录（`build/`、`install/`、`log/`，不入库）。

包内骨架固定为：`include/<ns>/` · `src/` · `test/` · `cmake/` · `launch/` · `config/` ·
`scripts/` · **`apps/`（C++ 可执行小工具）** · **`data/`（polkit 等非源码资产）**。

## 目录结构

```text
.
├── README.md                    本仓定位、接口、上下游
├── AGENTS.md                    AI 协作规范
├── plan.md                      开发计划与进度
├── decision.md                  关键工程决策日志
├── tree.md                      本文件
├── CODEOWNERS                   Review 自动分派
├── .clang-format                组织 C/C++ 格式配置（CI lint-c 依赖）
├── .diesel-layer                 所属层与依赖边界（CI 校验）
├── .gitignore
├── docs/
│   ├── time_and_clock.md        时钟域与 use_sim_time 语义
│   ├── parameter_system.md      参数 schema / 校验 / 热加载设计
│   ├── config_stack.md          分层配置、include、env 与导出
│   ├── architecture_layers.md   三层契约：Exchange / Hardware Adapted / Lower Driver（Issue #17）
│   ├── hal_architecture.md      Adapted 生命周期、帧池与零拷贝、厂商码归属、总线与物理链路分界
│   ├── hal_sensor_driver_research.md  海康 / Livox SDK 封装调研
│   ├── driver_livox.md          Livox 驱动：运行时、解析、组帧与时间语义
│   ├── driver_hikvision.md      海康 MVS 驱动：接入序列、隔离与时间戳
│   ├── camera_config.md         相机配置键空间、分级与动态参数契约
│   ├── driver_deployment.md     SDK2 / 网络 / PPS-PTP 部署
│   ├── net_bootstrap.md         特权网络自举与 polkit 动作
│   ├── sdk_packaging_survey.md  厂商相机 SDK 打包与调用横评
│   ├── robolink_protocol_review.md  候选 RoboLink 线协议对账（待电控逐字节确认）
│   └── robolink_spec_pin.md     协议 §x.y 锚点表：行号 + 逐字摘录（注释引用必须在此登记）
├── src/
│   ├── diesel_platform_core/     合并包：L1 core + Hardware Adapted（不依赖 ROS）
│   │   ├── CMakeLists.txt
│   │   ├── package.xml          build_type=cmake，供 colcon 识别
│   │   ├── cmake/
│   │   │   └── diesel_platform_coreConfig.cmake.in
│   │   ├── include/diesel/platform/
│   │   │   ├── time/            Duration · Timestamp · Clock
│   │   │   ├── param/           schema · snapshot · store · source · manager
│   │   │   ├── result/          ErrorCode · Error · Result<T>
│   │   │   ├── container/       有界 SPSC 队列（header-only，每槽原子序号配对）
│   │   │   ├── config/          document · resolver · snapshot · exporter · tool
│   │   │   ├── adapted/         Hardware Adapted 层：Device · Camera · Lidar · 帧 · FrameLease/FramePool
│   │   │   │                    · ConfigBinder · 厂商码翻译（mvs_error / livox_packet_error）
│   │   │   │                    types.hpp 的 PixelFormat 枚举表是像素格式唯一事实来源
│   │   │   └── link/            Lower Driver 层的总线抽象（名称不随 adapted 改名）：
│   │   │                        UsbCdcPort · CRC · 组帧 · 帧解析 · 消息编解码 · HostLink
│   │   ├── src/
│   │   │   ├── time/clock.cpp
│   │   │   ├── param/           实现、内部校验与 YAML 工具
│   │   │   ├── result/error.cpp
│   │   │   ├── config/          resolver · exporter · tool
│   │   │   ├── net/             probe · process · netlink_wire · NM/netlink 后端 · plan/ensure_link · polkit · bootstrap
│   │   │   ├── link/            USB CDC 设备 · CRC-32 · 帧/字节流 · 编解码 · 主机链路
│   │   │   └── adapted/         config_binder · mvs_error · livox_packet_error
│   │   ├── test/
│   │   │   ├── support/         跨进程唯一临时路径（unique_temp_path.hpp）
│   │   │   ├── time/            时钟单测
│   │   │   ├── param/           参数系统单测
│   │   │   ├── result/          错误码 / Result 单测
│   │   │   ├── container/       SPSC 队列单测
│   │   │   ├── config/          分层 / include / env / 导出单测
│   │   │   ├── net/             MTU / 计划 / 回滚 / 跨桥 / netlink 回包 / 进程收流 / polkit / bootstrap 单测
│   │   │   ├── link/            设备生命周期 · CRC · 组帧 · 解析 · 编解码 · 链路单测
│   │   │   └── adapted/         类型 / 帧池与租约 / ConfigBinder（含 bind_camera_tuning） / 厂商码翻译 / Fake 传感器单测
│   │   ├── apps/diesel_net_helper.cpp  特权网络自举 helper（pkexec）
│   │   └── data/polkit/         polkit 动作与可选免密规则
│   ├── diesel_platform_exchange/  Exchange 层：Device→Source 适配（纯 C++；ros target 需 -DDIESEL_PLATFORM_WITH_ROS=ON）
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── cmake/
│   │   │   └── diesel_platform_exchangeConfig.cmake.in
│   │   ├── include/diesel/platform/exchange/
│   │   │   ├── source.hpp       Source<FrameT> 抽象 + make_source(Camera/Lidar)
│   │   │   ├── binding.hpp      绑定守卫 detail::BindingGuard（先解绑、再释放设备；含只读 is_device_bound）
│   │   │   ├── ipc.hpp          进程内直通端口（exchange_ipc，零拷贝 FrameLease）
│   │   │   └── ros.hpp          ROS 2 发布端口（exchange_ros，仅 WITH_ROS=ON）
│   │   ├── src/
│   │   │   ├── binding.cpp      设备绑定表（同一 Device 只允许一个 Source；条目在锁外析构）
│   │   │   ├── ipc.cpp          exchange_ipc 实现
│   │   │   └── ros_source.cpp   exchange_ros 实现
│   │   └── test/                Source 契约 / ipc 出口等价性 / ros 时间对照单测
│   ├── diesel_platform_driver_livox/  Livox SDK2 驱动（纯 CMake，不依赖 ROS）
│   │   ├── CMakeLists.txt
│   │   ├── package.xml
│   │   ├── cmake/
│   │   │   ├── FindLivoxSDK2.cmake  暴露 LivoxSDK2::shared
│   │   │   └── diesel_platform_driver_livoxConfig.cmake.in
│   │   ├── include/diesel/platform/driver/livox/
│   │   │   └── lidar.hpp        公共工厂（无 SDK 类型）
│   │   ├── src/livox/
│   │   │   ├── lidar.cpp/.hpp   生命周期、配置、解析线程
│   │   │   ├── livox_control.cpp/.hpp  控制面重试 + 读回校验
│   │   │   ├── lidar_public_factory.cpp  公共 make_lidar（后端对象）
│   │   │   ├── livox_runtime.cpp/.hpp  进程级 SDK 单例与 handle 路由
│   │   │   ├── livox_api.hpp    SDK 函数表抽象
│   │   │   ├── livox_api_real.cpp   SDK ON 时的真实实现
│   │   │   ├── livox_api_stub.cpp   SDK OFF 时的 stub
│   │   │   ├── livox_control_await.cpp/.hpp  token 匹配的应答注册表（Issue #11）
│   │   │   ├── packet_parser.cpp/.hpp  36 字节头与点/IMU 解析
│   │   │   ├── frame_assembler.cpp/.hpp  组帧与逐点时间
│   │   │   └── config_json.cpp/.hpp  Livox 网络 JSON
│   │   ├── apps/
│   │   │   ├── livox_dump.cpp   点云导出（PCD/PPM/流式 stdout）与自检
│   │   │   ├── livox_config.cpp 雷达参数读回/下发/再校验
│   │   │   └── lidar_up.cpp     一键自举：网络 + 配置 + 取帧健康确认
│   │   └── test/livox/          mock 单测 + backend 能力测试
│   └── diesel_platform_driver_hikvision/  海康 MVS 驱动（纯 CMake，不依赖 ROS）
│       ├── CMakeLists.txt
│       ├── package.xml
│       ├── cmake/
│       │   ├── FindMVS.cmake    暴露 MVS::MvCameraControl（可与官方 CONFIG 互换）
│       │   └── diesel_platform_driver_hikvisionConfig.cmake.in
│       ├── include/diesel/platform/driver/hikvision/
│       │   └── camera.hpp       公共工厂（无 SDK 类型）
│       ├── src/hikvision/
│       │   ├── camera.cpp/.hpp  生命周期、设备选择、取流线程、帧发布
│       │   ├── camera_bootstrap.cpp/.hpp  相机地址规划（LLA / 同网段 / 复用桥上地址）
│       │   ├── camera_factory.cpp/.hpp  注入 MvsApi 的内部工厂
│       │   ├── camera_public_factory.cpp  公共 make_camera（取后端）
│       │   ├── mvs_api.hpp      MVS 函数表抽象
│       │   ├── mvs_api_real.cpp MVS ON 时的真实实现
│       │   ├── mvs_api_stub.cpp MVS OFF 时的 stub
│       │   ├── mvs_nodes.cpp/.hpp   CameraConfig/CameraTuning → 节点名与值（含像素格式映射域）
│       │   ├── mvs_error.cpp/.hpp   MV_E_* → ErrorCode 映射
│       │   └── timestamp.cpp/.hpp   PTP / 标定偏移 / 主机接收三路径换算
│       ├── apps/
│       │   ├── camera_dump.cpp  配置 + 取 N 帧 + 帧率/丢帧统计 + --view 预览
│       │   ├── camera_up.cpp    一键自举：挂桥 + 地址 + MTU + 取帧健康确认
│       │   └── viewer.cpp/.hpp  SDL2 预览窗口（8 位 Mono/Bayer → RGB24）
│       └── test/hikvision/      mock 单测（生命周期/映射/时间戳/地址规划/后端能力）
├── scripts/
│   └── ci/                      仓内 CI 门禁脚本（ci.yml 只负责调用）
│       ├── check-dir-layout.sh  目录规范：包位置/包名/`tools/`/`include`+`test`
│       └── check-layer-gate.sh  依赖方向：.diesel-layer 层号与更高层仓引用
└── .github/
    └── workflows/
        └── ci.yml               组织 CI 模板调用 + 仓内四类门禁作业
```

> `scripts/ci/*.sh` 都带 `--self-test`：在临时目录造最小结构并注入一次违规，断言脚本
> 对违规返回非零。CI 里 `check-dir-layout` / `check-layer-gate` 两个作业先跑自检再跑真实
> 校验，把「故意违规必须红」固化成长期门禁。

> Hardware Adapted 层（同包 `adapted` target）已落地；`link` target 属 **Lower Driver 层**，
> 其 USB CDC 与候选 RoboLink 编解码、主机链路
> 已离线全绿（尚无装配程序，未与 MCU 固件联调）。v0.2 协议对齐后测试数据在
> `src/diesel_platform_core/test/link/data/`（固件黄金向量 `golden_v0_2.txt` 及其来源说明）；Livox 驱动已落地（mock 全绿，真实 SDK 待部署验证）；
> Hikvision 驱动已落地（mock 全绿，MV-CS004-10GC 实机取流已验证）；
> Exchange 层包 `diesel_platform_exchange` 已落地（ipc 直通 + 可选 ros 发布，时间语义对照有单测）；
> `link` 与以上驱动同属 Lower Driver 层。ROS 适配层按计划加入。

> PR #6本地修订：`mvs_nodes`兼容三类tick频率节点；读取异常保留计数和厂商码，
> 配置映射与相机生命周期测试覆盖回退、非法范围及打开后诊断不丢失。

## 目录职责

| 路径 | 职责 | 依赖约束 |
|---|---|---|
| `src/diesel_platform_core/` | L1 基底（时间/时钟、参数系统、配置、错误码、SPSC）+ **Hardware Adapted 层**（`adapted` target：设备抽象、帧池租约、厂商码翻译；`link` target：Lower Driver 层物理链路抽象） | **不得依赖 ROS 2、不得依赖任何业务仓** |
| `src/diesel_platform_exchange/` | **Exchange 层**：Device→Source 适配；两通道——`exchange_ipc` 零拷贝直通 / `exchange_ros`（仅 `WITH_ROS=ON`）发布，时间字段原样透传 | 只依赖 `diesel_platform::adapted`；只有 `exchange_ros` 可依赖 `rclcpp` / `sensor_msgs` |
| `src/diesel_platform_driver_livox/` | **Lower Driver 层**：Livox SDK2 驱动 | 只依赖 `diesel_platform::adapted` / `::net` |
| `src/diesel_platform_driver_hikvision/` | **Lower Driver 层**：海康 MVS 驱动 | 只依赖 `diesel_platform::adapted` / `::net` |
| `docs/` | 设计文档 | — |
| `scripts/ci/` | 仓内 CI 门禁脚本：目录规范、依赖方向；均带 `--self-test` 负例自检 | 只用 bash + git + grep；不引入第三方依赖 |
| `.github/workflows/ci.yml` | CI 入口：公共门禁走组织仓可复用工作流，单仓专用门禁在本仓内联 | 不得引用组织仓已删除的 reusable workflow；作业不得以「跳过」掩盖探测失败 |
| `.diesel-layer` | 声明 `layer: L1`、`depends_on_layers: [X2]` | CI 校验依赖方向 |

## 命名规则

- 包目录名与 `package.xml` 的 `<name>` 必须一致，且**不得与仓同名**（核心包用 `_core` 后缀）。
- 包名格式：`diesel_<层职能>[_<角色>]`；角色后缀取封闭词表：`core` `adapted` `net` `link` `driver_<vendor>` `exchange_ros` `exchange_ipc` `ros` `bringup`。
  `hal` 已从词表移除（2026-12-09 三层重构：语义改为 Hardware Adapted，见 [docs/architecture_layers.md](docs/architecture_layers.md) §4）。
- C++ 可执行小工具进 `apps/`，不使用 `tools/`；非源码资产（polkit/udev/规则）进 `data/`。

## 记录约束

MUST NOT 记录以下内容：

- `build/`、`install/`、`log/`、`.git/` 等依赖与产物目录
- 临时文件、缓存文件、日志文件

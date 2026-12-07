# PR 提审稿：`dev` → `main`（平台基础层首个里程碑）

> 说明：本文档是**提审稿**，同时是拟写入 GitHub PR 描述的正文。
> 建 PR 前需先按组织 [`foray_docs/repository_structure.md` §6.1](https://github.com/ZQU-Foray/foray_docs/blob/main/repository_structure.md)
> 把 `main` 的「初始化空仓」状态裁定掉（见 §11 准备清单第 2 条）。

| 项 | 值 |
|---|---|
| 源分支 / 目标分支 | `dev` → `main` |
| 范围 | `origin/main` = `d113af5`（2026-09-25 初始化仓库结构） → `origin/dev` = **`6813659`**（2026-12-06） |
| 规模 | 151 个普通提交 + 29 个合并提交；217 个文件，+37 260 / −58 行；重命名 1（`.foray-layer` → `.diesel-layer`） |
| 建议合并方式 | **Create a merge commit**（不 squash：151 个逻辑单元的 `decision.md` 留痕与批次边界要保留） |
| 建议标题 | `release(platform): L1 核心 + HAL 抽象 + 双传感器驱动 + 候选 RoboLink 首发（M1–M14 / B0–B8）` |
| 评审基线 | 组织规范 ≥1 人 Review；`main` 已开保护，`required_approving_review_count = 1`、禁 force push/删除、`enforce_admins = false` |
| PR 中不要挂的标签 | 不加 `no-merge`；就绪前保持 Draft |

---

## 1. 变更总述

本仓从「初始化空仓」一次性推进到**可独立构建、测试、安装、被下游 `find_package` 消费**的
C++17 平台基础层（不依赖 ROS 即可构建）：

- **3 个 CMake 包**：
  - `diesel_platform_core`：时间/时钟、参数系统、通用错误码、SPSC 容器、分层配置栈、
    L1/L2 同步原语、HAL 抽象（Device/Camera/Lidar、`FramePool`、`FrameLease`、配置 binder）、
    网络自举（NM 优先 / netlink 回退 + `diesel-net-helper`）、link（USB CDC + 候选 RoboLink v0.2）；
  - `diesel_platform_driver_hikvision`：MV-CS004-10GC 相机驱动（`MvsApi` 虚接口隔离 SDK）；
  - `diesel_platform_driver_livox`：Mid-360s 雷达驱动（`LivoxApi` 函数表隔离 SDK2）；
- 两个驱动**默认不依赖厂商 SDK**（stub 后端构建 + mock 单测），开关见 §4；
- 全仓 `foray_*` → `diesel_*` 命名迁移落位（仓名沿用组织 P4 方案，代码内 namespace
  `foray::` → `diesel::`、`.foray-layer` → `.diesel-layer`）；
- 仓根收拢为 colcon 空间根：三个包迁入 `src/`，工具进 `apps/`、polkit 进 `data/polkit/`；
- CI 从组织模板补齐到 9 个作业，并修掉「目录改布局后 `build-cmake` 静默跳过」的假绿灯；
- 文档五件套 + `docs/` 13 篇设计说明 + `decision.md` 关键决策留痕。

## 2. 对外契约（需要下游注意的接口）

### 2.1 `find_package` 与导出

```cmake
find_package(diesel_platform_core REQUIRED)   # 导出 diesel_platform::core|hal|net|link
find_package(diesel_platform_driver_hikvision REQUIRED)
find_package(diesel_platform_driver_livox REQUIRED)
```

- 导出命名空间为 `diesel_platform::core|hal|net|link`；包名为 `diesel_platform_core`
  （M14 由 `diesel_platform` 更名，`find_package(diesel_platform)` 在 `main` 上未发布过，
  无下游迁移负担）；
- 驱动安装后导出能力宏 `DIESEL_DRIVER_LIVOX_HAS_SDK=0/1`（下游用 `#if` 判断，不猜路径）；
- `DIESEL_PLATFORM_NET_HELPER` 是**导出变量**（helper 绝对路径），不是输入选项，不要手写。

### 2.2 公共 C++ API（README「接口」表为权威）

`diesel::platform::time` · `param` · `result` · `container` · `config` · `hal` ·
`net` · `link`，以及 `diesel::platform::driver::hikvision` / `::livox` 各一个工厂函数。
48 个 core 公共头 + 2 个驱动公共头，公共 API 均带 Doxygen；公共头不含任何 SDK 类型。

### 2.3 ROS 2 话题/服务/参数

**本仓当前不定义 ROS 话题/服务/参数**——它是 C++ 库，跨进程契约由 `diesel_interfaces`（X2）
定义，ROS 适配层尚未开始。因此本次合入**不引入任何 `main` 上不存在的 ROS 接口契约**。

## 3. 主要变更分批（按合入顺序）

| 批次 | 内容 | 落点 |
|---|---|---|
| feat/l1-foundation (#1) | 时间时钟、参数系统（schema + 校验 + 热加载）、错误码 | M1 前置 |
| feat/usb-cdc (#3) | USB CDC 原始字节、CRC-32/ISO-HDLC、候选 RoboLink 组帧/解析/编解码 | M12 |
| feat/hiksdk (#2) + 同步 | Hikvision 驱动、HAL 类型、`FramePool`/`FrameLease`、配置 binder | M2–M8 |
| refactor/layout-naming (#4) | `src/<包>` 布局、`_core` 更名、`apps/` `data/polkit/` 归位、CI `dir-layout` | M14 |
| feat/diesel-naming (#7) | `foray` → `diesel` 命名迁移、`.diesel-layer` | P2–P4 |
| fix/hikvision-device-clock (#6) | 相机 tick 频率兼容与错误诊断 | 2026-11-14 |
| fix/defect-remediation-b0-b8 (#8) | **B0–B8 缺陷整治全批次**（见 §3.1） | 2026-12-05/06 |
| fix/hik-grab-race (#9) | 先发布 `kStreaming` 再起取流线程，避免 `kError` 被覆盖 | 2026-12-06 |
| 未随批次合入 | `feat/hiksdk`、`refactor/layout-naming`、`fix/hal-audit-remediation` 远端分支仍存在，均已并入 `dev` | — |

### 3.1 B0–B8 缺陷整治批次（`decision.md` 有逐条留痕）

| 编号 | 结论要点 |
|---|---|
| B0 | 测试卫生：临时文件按 pid 唯一命名（`ctest -j8` 并行安全）、用例名实相符、测试目标重建纪律 |
| B1 | CMake 打包：安装导出无绝对路径、下游 `find_package` 可消费 |
| B2 | CI 门禁：修掉布局改后 `build-cmake` 静默跳过；`lint-c` 固定 PyPI `clang-format==18.1.8` |
| B3 | 配置栈加固：include 深度/文件数上限（32/1000）、多余 `DIESEL_*` 与跨 include 重复键报错、`schema_json` 改嵌套、`hot_reloadable` 默认 `false`、SPSC 每槽原子序号配对、`FramePool::dropped()` 修正读者持有期漏计 |
| B4 | 相机契约统一：像素格式以 `types.hpp` 为唯一事实源、自动曝光不下发 `ExposureTime`、帧率与触发互斥为配置期错误、`camera.net_export` 补实现 |
| B5 | RoboLink v0.2 对齐：载荷长度改「≥ 最小长度」、消息体校验双向同口径、判活只认 STATUS 类帧、控制安全闸默认关闭（Release 下 `set_control_enabled` 为空操作）、HELLO 能力分支、黄金向量入仓 |
| B6 | net helper：退出码权威映射、netlink 回包按报文校验长度、回滚幂等可重放 |
| B7 | 驱动：Livox 四条配置命令等待异步应答、SDK 回调类型按 SDK 要求、Hikvision PTP 枚举写 `GevIEEE1588=On` |
| B8 | 文档债：`plan.md`/`decision.md` 测试计数统一口径、`tree.md` 补登、`docs/robolink_spec_pin.md` 协议 § 锚点表、魔法数字来源注释（core / livox / hikvision 三处均已补） |

## 4. 构建选项（对外契约，完整表见 `plan.md`「构建选项速查」）

| 选项 | 包 | 默认 | 说明 |
|---|---|---|---|
| `DIESEL_PLATFORM_BUILD_TESTS` | 三包 | `ON` | 关闭可去 gtest 依赖 |
| `DIESEL_BUILD_DRIVER_HIKVISION` | hikvision | `OFF` | `OFF` 用 stub，`open()` 返回 `kSdkUnavailable` |
| `DIESEL_MVS_PROVIDER` / `DIESEL_MVS_ROOT` | hikvision | `SYSTEM` / 空 | `PREBUILT` 必须同时给 root |
| `DIESEL_BUILD_DRIVER_LIVOX` | livox | `OFF` | `OFF` 用 stub |
| `DIESEL_LIVOX_SDK_PROVIDER` / `LIVOX_SDK2_ROOT` | livox | `SYSTEM` / 空 | `PREBUILT` 只认该前缀 |
| `DIESEL_LIVOX_BUILD_TOOLS` / `DIESEL_HIKVISION_BUILD_TOOLS` | 驱动 | `OFF` | `livox_dump`/`livox_config`/`lidar_up`；`camera_dump`/`camera_up`/`viewer` |
| `DIESEL_INSTALL_POLKIT_RULE` | core | `OFF` | 装 `diesel-net-helper` 的 polkit 免密规则 |

## 5. 验证证据

### 5.1 CI（全量）

`dev` 尖端 `6813659` 的 push 运行 [47653344582](https://github.com/ZQU-Foray/diesel_platform/actions/runs/47653344582)：**9/9 成功**

`build-cmake` · `build-cmake-hikvision-sdk` · `build-cmake-livox-sdk` · `build-ros2` ·
`dir-layout` · `layer-gate` · `lint-c` · `lint-python` · `test-python`

> 注：`dev` 上次红在 `403f408` 的 `build-cmake` 作业，随后 #9 合入后 `6813659` 全绿。
> 文本日志只能读到失败步骤的调试输出、读不出具体断言，所以「`403f408` 为什么红」未在本 PR 下定论；
> 请 Reviewer 以 `6813659` 的 9/9 绿为准。

### 5.2 本地复验（2026-12-06，在 `origin/dev` 的干净 detached worktree 里从零构建，验完已清理）

环境：Ubuntu 22.04 / GCC 11.4.0 / CMake 3.22 / GTest 1.11.0 / yaml-cpp 系统包；三个包独立构建，
core 先 `cmake --install` 到独立前缀，驱动 `-DCMAKE_PREFIX_PATH=<前缀>` 消费并开 `OFF` stub。

| 项 | 命令 | 结果 |
|---|---|---|
| core | `cmake -S src/diesel_platform_core -B b/core -DCMAKE_BUILD_TYPE=Release -DDIESEL_PLATFORM_BUILD_TESTS=ON` → build → `ctest -j8` | **308/308 通过**（Release 下 2 条 RoboLink 控制闸用例 Skipped，属 B5-4 设计行为） |
| hikvision（stub） | 同上 + `-DDIESEL_BUILD_DRIVER_HIKVISION=OFF` | **108/108 通过** |
| livox（stub） | 同上 + `-DDIESEL_BUILD_DRIVER_LIVOX=OFF` | **45/45 通过** |
| 格式门禁 | `git ls-files -z -- '*.c' '*.h' '*.cc' '*.cpp' '*.hpp' \| xargs -0 -r clang-format --dry-run --Werror`（PyPI `clang-format==18.1.8`） | 通过（0 违规） |
| TSan | core `-fsanitize=thread` RelWithDebInfo + `setarch -R ctest` | **308/308 通过** |

> TSan 在本机内核 6.x + GCC 11 下直接跑会 `FATAL: ThreadSanitizer: unexpected memory mapping`
> （ASLR 与 TSan 地址空间布局冲突），用 `setarch $(uname -m) -R` 关 ASLR 后正常跑完。
> CI 每个作业约 1–3 分钟，不代表本机长跑结论。

## 6. 已知局限 / 实机验收状态（**不构成阻塞，但请 Reviewer 明确接受**）

| 项 | 现状 | 风险 | 后续 |
|---|---|---|---|
| RoboLink v0.2 | 仅离线：黄金向量 + mock + 状态机；**未与 MCU 固件逐字节对账**，未接真机 | Release 构建下控制安全闸默认关闭（`control_enabled_` 恒 false），**生产二进制无下发控制帧路径** | `plan.md` 三个未勾选项；对账前不向硬件发控制指令 |
| Livox 雷达 | 真实 SDK2 构建 + HIL 已过（Mid-360s `192.168.1.195`，2–3 帧 × 20 064 点、IMU、PCD/PPM）；**双回波 `0x11` 未做** | 单回波可用 | 后续单元 |
| Hikvision 相机 | MV-CS004-10GC 实机取流已过（720×540 @ 118–127 Hz、200 帧 0 丢包、ROI/曝光/软触发）；**拔插恢复与 30 分钟长跑未做** | 掉线恢复只有单测覆盖 | 部署文档 §4 待补 |
| 网络自举 | plan/rollback/helper 有单测；`diesel-net-helper` 经 pkexec 实机生效；**相机口 `enp0s13f0u1` 自举与雷达复连待现场** | 需现场授权改网络 | HIL 清单 |
| ROS 适配层 | 未开始（`use_sim_time` 语义已冻结） | — | 下一里程碑 |
| `package.xml` license | 三包仍为 `<license>TODO</license>`，GitHub 未选许可证 | **Release 阻塞项**：首次公开稳定快照不应用 TODO 投递 | §11 第 3 条 |
| `DIESEL_*` 新选项 | 会让旧配置触发「多余 `DIESEL_*` 报错」 | 仅影响带自定义环境变量的本仓构建 | 部署说明已列 `BUILD_OPTIONS` |

## 7. 文档同步情况

- `README.md`：定位、快速开始（core / Livox / ROS 2 三种构建路径）、依赖、接口表全部重写；
- `tree.md`：三包目录树、`apps/`、`data/polkit/`、`docs/` 13 篇全部登记；
- `plan.md`：M1–M14 交付物、**「测试计数口径」权威表**（Release + stub + `until-fail:10` 三限定词）、
  构建选项速查、协议 § 引用规则、`Agent State`；
- `decision.md`：932 行，包合并、时钟域、`FramePool` 语义、RoboLink v0.2、net helper 退出码、
  M14 布局、B3–B8 每一条的 `Reason / Alternatives / Rejected`；
- `docs/`：13 篇设计说明；`docs/robolink_spec_pin.md` 为协议 § 锚点表。

## 8. 合入后动作（建议写进 Release notes）

1. 打 tag `v0.1.0`，附本文 §2 的对外契约与 §6 的已知局限；
2. 在 `diesel_ws/.repos` 把 `diesel_platform` pin 到 `v0.1.0`；
3. 开 `main` 的 `required_status_checks`（当前**未配置**，保护只要求 1 人 Review）；
4. 把 `feat/hiksdk`、`refactor/layout-naming`、`fix/hal-audit-remediation` 三个已并入的分支
   在 GitHub 上标记或删除，避免与 `main` 出现分叉假象；
5. 后续 `feat/*` 一律从 `main` 重新切出（`main` 一夜之间落后 178 个提交，从旧点切会踩坑）。

## 9. 风险与 Reviewer 关注点

1. **重命名不降级保留**：`foray::` → `diesel::`、`.foray-layer` → `.diesel-layer` 是破坏性变更，
   但因 `main` 上从未发布过源码，影响面 = 远端旧分支（`feat/*`、`refactor/*`）——
   它们都已并入 `dev`，合入后可回收；
2. **测试计数口径与 `plan.md` 表不一致**：`plan.md`/`decision.md` 权威表写 hikvision **107**，
   本地 Release 实测 **108**（B3 批次新增的用例在 B8 计数之后加入，表未回填；另有 `plan.md`
   的 Debug 307 / Release 308 两行在 M12 快照里写反）。本 PR **不改文档数值**（归属 `plan.md`
   维护者），请 Review 时确认口径表由谁回填；
3. **`clang-format` 门禁依赖 PyPI 18.1.8**：本机 `~/.local/bin/clang-format` 是 23.1.5，
   直接用它会把合规代码判红 2 890 条；复现时务必按 CI 口径装版本；
4. **CI 不锁 required status checks**：`main` 保护未配置必需检查，绿灯靠自觉；
   建议本次合入后立即补上（§8 第 3 条）；
5. **B5 控制闸语义**：Release 下 `RoboLinkHostLink` 的 2 条用例 `GTEST_SKIP()`，
   `ctest` 计数仍是 308/308 通过 + 2 skipped —— Review 时不要当成回归。

## 10. Reviewer checklist

- [ ] §2 对外契约（`find_package` 名、导出 target、能力宏）确认无异议
- [ ] §4 构建选项表与 `plan.md` 一致
- [ ] §6 已知局限全部被接受，且有跟进条目（`plan.md` 未勾选项）
- [ ] `package.xml` license 归属人明确（§11 第 3 条）
- [ ] §9 第 2 条「测试计数表回填」负责人确认
- [ ] 合并方式选 merge commit，并打 `v0.1.0`

## 11. 准备清单（建 PR 前要做的决定）

1. **`foray_docs` 已知欠账**：`repository_structure.md` §10 把 `foray_docs` 自身列进了更名范围，
   实际不在范围（只改仓名不改该行）；该文档在别的仓，本 PR 不碰。
2. **`main` 的「初始化空仓」裁定**：`main` 上只有 1 个初始化提交，按 §6.1 的规范 `main` 承载稳定快照；
   要么接受一次 dev→main 的首发合并（本稿按此写），要么先在组织层明确首发的例外，避免被 reviewer
   按「所有 PR 目标是 dev」打回。
3. **license 由谁填**：三包 `package.xml` 的 `<license>TODO</license>` 与 GitHub 许可证选择必须
   在合入前定下来（填了会触发复审，故本稿不动它）。
4. **测试计数表回填**：hikvision `107 → 108`、`plan.md` 的 Debug/Release 两行写反，由谁回填。
5. **CI 必需检查**：`main` 未配置 required status checks，建议随本次合入一起开启。

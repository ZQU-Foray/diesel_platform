# RoboLink 协议文本出处锚点

## 为什么有这份文件

本仓代码注释里引用了大量 `§x.y`（帧布局、HELLO、状态机等）。**这些章节号不是本仓写的**，
它们指向组织协议文本 `diesel_interfaces` 的 `protocol/robolink.md`。

本仓 `docs/` 下没有该文本的副本，`docs/robolink_protocol_review.md` 也只外引不回抄。
所以读代码的人看到 `§4.1` 时，**无法在本仓内核对**——只能靠这份锚点去外部仓库查。

## 锚点

| 项 | 值 |
|---|---|
| 仓 | `diesel_interfaces`（组织仓库，本仓只读依赖） |
| 路径 | `protocol/robolink.md` |
| 协议版本 | RoboLink v0.2（候选） |
| 最后核对时间 | 2026-12-05 |

## 已核对的章节号（逐字原文摘录）

核对命令（在 `diesel_interfaces` 检出根目录执行）：

```bash
grep -n "1.1 帧布局\|整帧长度\|max_frame_bytes\|按默认 50\|5.1 状态机" protocol/robolink.md
```

| § | 用途 | 原文行 | 摘录 |
|---|---|---|---|
| §1.1 | 帧层整帧上限 512 | :60 | `帧头 14 B；整帧长度 ∈ [18, 512] B。` |
| §1.1 | Frame Length 字段取值域 | :70 | `\| Frame Length \| … \| u16 / B \| [18, 512] \| 越界判头错 \|` |
| §4.1 | HELLO 心跳默认 50 | :153 | `\| 18..19 \| heartbeat_period_ms \| 本端心跳周期 \| u16 / ms \| > 0 \| 0 视为非法，按默认 50 处理【补注】 \|` |
| §4.1 | max_frame_bytes：MCU 报 512、PC 报 ≥96 | :154 | `\| 20..21 \| max_frame_bytes \| 本端**可接收**的最大帧 \| u16 / B \| MCU 报 512；PC 报 ≥ 96 \|` |
| §4.2 | HELLO_ACK 心跳语义同 HELLO | :164 | `\| 4..5 \| heartbeat_period_ms \| 本端心跳周期 \| u16 / ms \| > 0 \| 同 HELLO \|` |
| §4.7 | CONTROL_SNAPSHOT 48 B | :225 | `### 4.7 CONTROL_SNAPSHOT（48 B）` |
| §5.1 | 状态机标题 | :288 | `### 5.1 状态机` |

## 维护规则

1. 新增任何 `§x.y` 引用前，**必须在上表补一行**，写明行号与逐字摘录。
2. 上表里没有的 § 号，代码注释中**不得出现**——写不出出处的数字，注释里只能写「暂定值 / 联调确认」。
3. 组织协议文本升版时，逐行复核本表，并更新「最后核对时间」。

## 已知局限

- §5.1 在协议原文里**没有**「心跳默认 20 ms」这句话；`20 ms` 出自本仓
  `src/diesel_platform_core/src/link/robolink_host_link.cpp` 的 `kHeartbeatMs` 常量。
  引用时不要挂到 §5.1 名下。
- 协议文本本身标注为「候选」，实机联调后可能变更。

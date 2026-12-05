# RoboLink 黄金向量（测试数据）

## 来源

| 项 | 值 |
|---|---|
| 上游仓库 | `foray_mcu` |
| 上游路径 | `foray_mcu/test/data/robolink/golden_v0_2.txt` |
| 上游生成器 | `foray_mcu/tool/robolink/make_golden.py`（CRC 为 Python `zlib.crc32`） |
| 协议版本 | RoboLink **v0.2**，`foray_interfaces/protocol/robolink.md` 提交 `5973436` |
| 拷贝时 sha256 | `4a320bf161232722cd13e4b1e07191fe2ef56ed915a6d39d6cdc5f5415c3755f` |

本文件是本仓内的**只读副本**，内容不得手改；协议升版时由上游重新生成后整份覆盖，
并同步更新上表的协议版本、提交号与 sha256。`test/link/robolink_golden_vector_test.cpp`
逐行读取并校验 sha256，任何手工改动都会让测试失败。

## 格式

每行 `<名称> <期望> <十六进制字节>`，`#` 开头为注释。`期望` 字段的语义：

| 期望 | 含义 |
|---|---|
| `ok` | 合法帧，`decode_frame` 必须接受 |
| `crc` / `header` / `unknown_type` / `slot_flags` / `class` / `length` / `short` / `layout` / `ack_flag` | 帧层或槽位层非法，必须在 `decode_frame` 被拒 |
| `payload` | 帧层合法但消息体非法（保留位、枚举白名单、非有限浮点），必须在 `decode_frame` 被拒 |

`mcu_status_attitude`、`mcu_attitude_invalid` 是多槽帧，用于验证槽位连续解析；
`pc_control_extended`（56 B 控制载荷）是**唯一**由「精确相等」放宽为「≥ 最小长度」
而改变结论的向量，见 `decision.md`「2026-12-05 RoboLink v0.2 协议对齐（B5 批次）」第 1 条。

## 使用方

- `test/link/robolink_golden_vector_test.cpp`：逐条比对「应受 / 应拒」、校验 sha256，
  并对已接受向量的关键字段逐项断言（uptime、safety_state、四元数、控制快照等）。
- `test/link/robolink_validation_matrix_test.cpp`：表驱动的接受/拒收矩阵，两侧都必须覆盖；
  它不读本文件，但覆盖同一批协议条款。
- `test/link/robolink_host_link_test.cpp`：主机状态机的 pty 用例。**pty 夹具实测笔记**
  （2026-12-05，Linux）：
  1. 打开 slave 时带 `O_NONBLOCK` 会让共享同一 `struct file` 的 master 也变非阻塞；
     `fcntl(F_SETFL)` 只改单个 fd，因此两侧都按非阻塞方式读写；
  2. 对 **master** 调 `tcsetattr(TCSANOW)` 会吞掉随后 slave→master 的字节，只能对 slave 设；
  3. `openpty` 默认 `iflag`/`oflag` 已是 `0x2400`/`0x5`（无 `ICRNL`/`INLCR`/`OPOST`），
     无需 `cfmakeraw`；只需关 `ECHO`，否则写入 master 的字节会被回灌；
  4. `tcsetattr` 生效有可观察的延迟，夹具 `open()` 后 `usleep` 再开始收发。
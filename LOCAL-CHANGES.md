# 本地修改说明（LOCAL CHANGES）

本仓库是 [Robot-Exp-Platform/libjaka-rs](https://github.com/Robot-Exp-Platform/libjaka-rs)
的 fork，为 [jaka-arm-workbench](https://github.com/Ygsm-XiaoB/jaka-arm-workbench)
（JAKA A5 视觉伺服工作台）提供驱动层，并在上游基础上追加了**伺服链路扩展**。

## 基线与差异

- **上游基线**：`9bf0584`（Robot-Exp-Platform/libjaka-rs @ main，2026-11-09）
- **完整差异**：[`local-changes-vs-9bf0584.diff`](local-changes-vs-9bf0584.diff)
  （40 个文件，+3960 / −1224 行；由
  `git --git-dir <上游clone> --work-tree <本目录> diff 9bf0584` 生成）

## 主要修改（按量级）

| 文件 | 改动 | 内容 |
| --- | --- | --- |
| `src/robot.rs` | ~2000 行 | 伺服链路扩展：`_servo_j_nowait` / `_servo_j_poll` / `_servo_j_drain`（8ms 只发不收 + 帧首取回执 + 退出前排空）、`is_in_servomove` 查询、`get_curr_tool_id` 等公开 API |
| `src/network.rs` | ~660 行 | TCP 收发重构：回执归属校验（`cmdName` 匹配，防 `servo_j` 迟到回执错位）、调试标记通道、drain 窗口语义 |
| `src/types/robot_state.rs` | ~320 行 | 状态字段扩展（`que_num` 解析、伺服状态语义） |
| `src/assets.rs` | ~250 行 | assets 导出与运行时下载逻辑适配 |
| 其余（`jaka_*.rs`、`ffi/`、`examples/` 等） | 小量 | 各型号构造器与 API 同步、类型对齐 |

设计约束（为什么这样改）见 jaka-arm-workbench 的 `docs/附录A_方案3时间戳调度与限幅追赶.md`
（伺服时序红线）与 `docs/附录B_方案3卡顿问题结论备忘.md`（回执错位根因）。

## 与上游的刻意偏差（非伺服扩展）

1. **删除 `assets/jaka.zip`**（47MB）：与解压后的 `assets/jaka/` 目录内容重复，
   `build.rs` 只读取解压目录。需要原始 zip 者从上游获取。
   运行时缺 assets 的回退下载 URL（`src/assets.rs`）仍指向上游 Release。
2. **删除 `.github/workflows/`**（CI.yml / release.yml / rust-clippy.yml）：
   上游 CI 引用其自身 runner 与 secrets，在本仓库只会持续红叉。
3. **`assets/jaka/` 只保留 A5 型号**（`jaka_a5.urdf` + `meshes/jaka_a5_meshes/`，
   ~7.9MB；上游含 21 个型号约 124MB）：本仓库服务于 jaka-arm-workbench
   （JAKA A5 工作台），其余型号的 URDF/mesh 需要者从上游
   [assets](https://github.com/Robot-Exp-Platform/libjaka-rs/tree/main/assets) 获取，
   放回本目录即可按型号名加载。删除已通过完整构建 + 单测验证
   （`cargo +nightly build --release --examples --features vision_cv` OK；
   143 passed / 0 failed，与删除前一致）。

## 与主仓的引用关系

`jaka-arm-workbench` 的 `my_arm_app/Cargo.toml` 以
`libjaka = { path = '../libjaka-rs-main' }` 引用本仓库——克隆时把本仓库放到
主仓旁边并命名为 `libjaka-rs-main`（主仓 README「构建」节有完整步骤）。

## 回馈上游

本仓库不是 GitHub 意义上的 fork 对象（fork 公共仓库无法保持私有），如需向上游
提 PR：在上游创建真 fork → 将本仓库的提交（或 `local-changes-vs-9bf0584.diff`）
应用上去 → 从该 fork 发起 PR。

## 许可证

延续上游 **Apache-2.0**（见 `LICENSE`）；本仓库的修改内容同样以 Apache-2.0 提供。

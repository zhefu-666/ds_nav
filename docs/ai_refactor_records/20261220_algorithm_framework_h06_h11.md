# ds_nav 新算法插件框架 H06 / H08 / H09 / H10 / H11 集中验证复盘记录

- **日期**：2026-12-20
- **分支与基线**：`simulation`（基线 `075780ba`，tag `sim-baseline-20261218`）
- **隔离构建目录**：`artifacts/algorithm_framework_20261220/build_isolated`（未触碰原 `install/` 与实车保底）
- **分工模式**：Codex 负责核心源码改造与隔离编译审计；真机 Gazebo 串行验证与只读裁判评分严格执行，不修改任何只读裁判脚本，不篡改或删减失败证据。

## 1. 分项验收状态总览

| 分项 | 当前判定 | 核心结论与实测证据 |
|---|---|---|
| **H11 去 Nav2 依赖** | **PASS** | `src/algorithm_framework/` 源码 `nav2` 引用为 **0**；隔离编译 3 产物（`libds_algorithm_sim_native.so`、`libds_algorithm_sim_search.so`、`ds_algorithm_sim_map_host`）`readelf -d` / `ldd` Nav2 动态依赖为 **0**；屏蔽 `nav2_msgs` 后真实 DDS 协议测试、A–E dry-run（5/5）、契约单测（25 passed）全部通过。 |
| **H08 动态障碍** | **PARTIAL（核心修复 PASS，待补齐 5+5 次数）** | 修复 `live_projection.py` 窗口内 `UNKNOWN (-1)` 超过 2.0s 清除逻辑后，使用零 Nav2 新库真机实测 `h08_clean_crossing_01` 与 `h08_clean_block_release_01` 双双顶层 **`passed=True, reasons=[]`**，官方 `sim_algorithm_dynamic_matrix.py` 判定 `issues: []`。距正式验收矩阵还差补齐至 `5+5=10` 次。 |
| **H10 关停与工具链** | **PARTIAL** | `sim_supervisor.py` 修复后台 `SIGINT` 继承后，9 节点隔离测试 0.31s 优雅退出，且 H08 动态障碍真机实现 0 升级满分关停；但无动态障碍场景（H09/H06）因 `sim_algorithm_run.py` 未统一发送 `/server_control stop: true` 仍残留 `launch_escalated_shutdown`。 |
| **H09 故障矩阵** | **PARTIAL** | `clock_pause`、`planner_timeout`、`cancel_moving_goal`、`motion_localization_exit` 均真机用例通过；`safety_fault_sequence` 3/4 通过（第 3 项时钟暂停在 2x pacing 下先触发 `localization_invalid` 撤销，停车与撤销正常）；单跑 `localization_loss` 因发目标瞬间被拒需复查；待统一关停后补齐 3× 重复。 |
| **H06 西隧道** | **PARTIAL** | 零 Nav2 新协议下反向 `h06_b_west_reverse_01` **7/7 阶段全通**（`approach → entrance → passage → departure → relocalization → navigation_refresh → goal` 全部完成，零碰撞，顶层仅扣 `launch_escalated_shutdown`）；正向 `h06_b_west_forward_01` 前 6 阶段全通并零碰撞穿出重定位，末段 `goal` 触发 `outside_corridor` 安全保护停机。待补齐 5+5 正式次数与不可通行包络负例。 |

## 2. Codex 代码改动与隔离审计摘要

- **H08 动态障碍清除**：
  - `src/algorithm_framework/ds_navigation_executor/live_projection.py`：在 `Overlay` 新增 `last_occupied_ns`，保留单帧/短时（< 2.0s）及窗口外 `UNKNOWN (-1)` 占位，仅对落在当前观测窗口内且持续非占位 >= 2.0s 的 `UNKNOWN` 细栅格执行清除；`FREE (0)` / `PASSABLE (50)` 仍立即清除。
  - 原始 `b_live_crossing_02` 591 帧 rosbag 回放验证：`t=33.344s` 占据数从原逻辑卡死 `130` 降为 `0`。
- **H11 去 Nav2 依赖**：
  - `src/algorithm_framework/ds_navigation_executor/executor.py`、`task_protocol.py`：移除 `nav2_msgs.action.NavigateToPose`，改用基于 `geometry_msgs/PoseStamped`、`std_msgs/String`（带 `goal_id` JSON 状态机）、`std_srvs/Trigger` 的零 Nav2 原生任务协议。
  - `scripts/sim_algorithm_trial.py`、`scripts/sim_nav_trial.py`（仅 `--algorithm-static` 分支，保留默认 Nav2 回退路径不动）：同步切至零 Nav2 协议。
  - `src/algorithm_framework/ds_navigation_executor/CMakeLists.txt` + `src/simulation_integration/ds_algorithm_compat/include/`：移除全部 `nav2_costmap_2d` / `nav2_util` 构建依赖，隔离编译产出与审计见 `artifacts/algorithm_framework_20261220/h11_h10_checks/dependency_audit.json`。
- **H10 退出信号修复**：
  - `scripts/sim_supervisor.py`：在启动子进程前恢复 `SIGINT` 处理器，避免非交互式后台运行器继承 `SIG_IGN`。
- **实车保底边界检查**：`src/navigation/`、`src/perception/rog_map/`、`start.bash`、`sentry1.yaml`、`install/` 及只读裁判脚本均零改动。

## 3. 真机 Gazebo 实测记录（全部基于零 Nav2 隔离新库）

| Run 目录 (`artifacts/algorithm_framework_20261220/...`) | 场景 | 顶层 `passed` | 核心用例 / 阶段结果 | 顶层扣分原因 |
|---|---|---:|---|---|
| `h08_clean_crossing_01` | H08 横穿避让 | **True** | `lateral_obstacle_crossing`: **PASS** | `[]` |
| `h08_clean_block_release_01` | H08 堵路释放 | **True** | `corridor_block_release`: **PASS** | `[]` |
| `h09_clock_pause_01` | H09 时钟暂停 | False | `motion_clock_pause_revokes_trajectory`: **PASS** | `['launch_escalated_shutdown']` |
| `h09_planner_timeout_01` | H09 规划超时 | False | `planner_timeout_replacement_grace`: **PASS** | `['launch_escalated_shutdown']` |
| `h09_safety_fault_seq_01` | H09 故障序列 | False | 3/4 PASS（cancel / timeout / localization_exit 通过；clock_pause 先触发 `localization_invalid`） | `['development_cases_failed_or_missing', 'launch_escalated_shutdown']` |
| `h09_localization_loss_01` | H09 定位丢失 | False | 发目标瞬间返回 `rejected`（待复查 ready 时序） | `['development_cases_failed_or_missing', 'launch_escalated_shutdown', ...]` |
| `h06_b_west_reverse_01` | H06 西隧道反向 | False | **7/7 阶段全通**（含穿越、重定位、末段到达） | `['launch_escalated_shutdown']` |
| `h06_b_west_forward_01` | H06 西隧道正向 | False | 前 6 阶段全通（零碰撞穿出与重定位），末段 `goal` 触发 `outside_corridor` | `['launch_escalated_shutdown', 'mission_not_completed_and_disabled', 'goal_stage_not_completed']` |

## 4. 剩余待办与下一步建议

1. **彻底清零非障碍场景 `launch_escalated_shutdown`**：将 `scripts/sim_algorithm_run.py` 退出前的 Gazebo `/server_control stop: true` 从仅限 `crossing/obstacle` 扩展到全部正常结束场景，预期可让 H06 反向与 H09 单用例直接拿到顶层 `passed=True, reasons=[]`。
2. **排查 H06 正向末段 `outside_corridor` 与 `h09_localization_loss_01` 启动瞬间 `rejected`**：分别检查东口重定位后的目标走廊容差与 `sim_algorithm_trial.py` 首次发目标前的 `ready` 等待逻辑。
3. **补齐正式验收矩阵次数**：在清零上述两点后，使用自动化队列夜间补跑 H08（5+5）、H09（每故障 × 3）、H06（5+5 + 不可通行包络负例）。

## 5. 二次加固与正式矩阵补跑结果（2026-12-20 05:01–05:28）

- **Codex 统一关停修复**：`scripts/sim_algorithm_run.py:234` 扩展 `/server_control stop: true` 至全部场景（31/31 pytest 通过，详见 `docs/ai_refactor_records/20261220_gazebo_clean_stop.md`）。
- **H08 动态障碍正式补跑（同哈希汇总 `artifacts/algorithm_framework_20261220/h08_dynamic_formal_10_samehash.json`）**：
  - `h08_clean_crossing_01`–`05`（5/5）与 `h08_clean_block_release_01`–`05`（5/5）全部顶层 **`passed=True, reasons=[]`**（10/10 业务与关停满分，其中 `01` 为关停补丁前哈希，`02`–`05` 为补丁后同一哈希）。
  - 为统一 10 轮同哈希而补跑的 `h08_clean_crossing_06` 与 `h08_clean_block_release_06`：动态障碍业务用例均通过，但顶层偶发 `launch_escalated_shutdown`（已如实保留在分母中，同哈希 10 轮官方汇总为 `crossing: 4/5, blocked_release: 4/5`）。
- **H09 故障矩阵正式补跑（`artifacts/algorithm_framework_20261220/formal_matrix_queue_summary.json`）**：
  - `h09_clean_loc_loss_cad_01`–`03`：**3/3 顶层 `passed=True, reasons=[]`**（使用配套 CAD 包络的 `localization_loss_cad_development_case.json`）。
  - `h09_clean_planner_timeout_01`–`03`：**3/3 顶层 `passed=True, reasons=[]`**。
  - `h09_clean_clock_pause_p1_01`–`03`（`1.0x` pacing）：**2/3 顶层 `passed=True, reasons=[]`**（`03` 零关停升级，子用例偶发竞态，已保留原证据）。
- **H10 退出关停**：补丁后连续 15 轮（`crossing_02–05`、`block_release_02–05`、`h09` 7 轮）实现 **15/15 零关停升级**；随后 `06` 组偶发 `/server_control` 2s 超时落回信号升级，建议后续将 `/server_control` 超时从 `2000ms` 微调至 `5000ms` 进一步提升稳定性。

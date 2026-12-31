# 独立仿真统一请求 Gazebo 关停改造记录

## User Intent

让 H09、H06、H05 等非障碍场景也在退出前请求 Gazebo 停止，覆盖失败试验。复核 H06 正向末段的越界判定，保持安全阈值，运行指定 pytest。

## Scope

仅调整 `scripts/sim_algorithm_run.py` 的清理条件和相邻注释。对 H06 做离线复核。

## Out of Scope

保留所有裁判脚本、实车回退链路、候选配置及历史证据。未修改执行器、栅格、launch 或测试文件。

## Explorer Findings

### Files inspected

- `scripts/sim_algorithm_run.py`、`scripts/sim_supervisor.py`、`scripts/sim_evidence_gate.py` 和仿真启动文件。
- `src/algorithm_framework/ds_navigation_executor/{grid,executor,plugins}.py`、`config/algorithm_framework/profiles/{b_static_sim.yaml,west_tunnel_candidate.json}`。
- `artifacts/algorithm_framework_20261220/` 下 H06、H08、H09 的运行和评分文件，H06 正向的 `sha256.json`、`framework.jsonl`、`trajectory.jsonl` 和任务结果。

### Active logic path

原先要求试验返回 0 且含 crossing 或 obstacle。H09 时钟暂停、规划超时和 H06 双向均未请求服务，launch 日志记录 SIGINT 等待 5 秒后升级到 SIGTERM。即使 supervisor 自身报告 clean，裁判仍检查 launch 日志。

### Data flow

修改前 H06 正向清单 42/42 项哈希一致。由原 profile 重建的地图版本为 `ad120405a7cb56065b610e7144e4b53b0cab2615041e8a5e99ff2c59945b8019`，与轨迹记录一致。原点 (-6.55, -3.55)，格宽 0.05 m。按 Grid.index 向下取整，安全掩膜要求距离变换值至少为 0.61 + √2 × 0.05 ≈ 0.680711 m。

| 坐标来源 | 地图或世界平面坐标 (m) | 栅格 | 栅格距离变换值 (m) | 安全掩膜 |
|---|---|---|---|---|
| 目标 | (0.15, 3.20) | (134, 135) | 0.70 | 通过 |
| 地图系估计 851.350 s | (0.146790, 3.200399) | (133, 135) | 0.70 | 通过 |
| 世界系真值 851.404 s，供对照 | (0.145946, 3.191954) | (133, 134) | 0.65 | 拒绝 |
| 地图系估计 851.450 s | (0.149259, 3.197195) | (133, 134) | 0.65 | 拒绝 |

执行器读取里程计并按测量时间变换到 map。独立记录中，失败前最近的估计距目标 2.902 mm，低于 y=3.20 m 分界线约 2.805 mm。按记录的 TF 和位姿复算与 pose_map 一致。终止事件未直接记录该 tick 的输入位姿。轨迹起点 843.812 s，时长 8.474863827 s，失败时刻 851.494 s，距离轨迹结束还有 0.792863827 s。

### Risk notes

未发现浮点取整错误。位置接近无法证明轨迹结束、航向合格及持续 0.5 s 低速。提前判成功会绕过安全约束。栅格距离变换值不能直接视作实物间隙。

### Recommended modification boundary

仅修改关停条件，保留 `executor.py:610` 的安全检查及后续终点判据。

## Modifier Changes

### Files changed

`scripts/sim_algorithm_run.py` 和本记录。

### Key changes

仅在未收到中断、当前运行持有 simulation 且进程仍存活时，请求当前隔离分区的 `/server_control` 执行 `stop: true`。

### Behavior preserved

保留服务 2000 ms 超时、子进程 4 s 超时、8 s 退出等待、异常记录和无条件 `close('simulation')` 兜底。试验返回码、失败原因和评分逻辑不变。

### Behavior intentionally adjusted

运行类型和试验结果不再限制关停请求。试验失败或尚未产生返回码时，符合进程条件也会请求停止。

### Notes

基于已有工作区修改做单处增量。脚本 SHA-256 由 `ae2b571191131e47bb42c7d4b639af6bb0a37c080ff3af3a753ac32f7ddfa962` 变为 `1698aa18b4340e4c6fb74111e72e541066d5c55a9449124ef9400bdf69163403`。

## Auditor Review

### Checks performed

- [x] 关键路径检查。临时进程替身测试 10 项通过，含普通场景、失败试验、未启动、已退出、中断、服务异常和超时回退。
- [x] diff 检查。与修改前副本对比仅一个修改块，`git diff --check -- scripts/sim_algorithm_run.py` 通过。
- [x] grep 检查。裁判脚本和候选 JSON 修改前后 SHA-256 一致。
- [x] 只读核对 launch 渲染环境、profile YAML 和地图输入。
- [x] 使用已有动态库执行下列测试，31 passed，0 skipped，37.94 s。

```bash
DS_ALGORITHM_TEST_LIBRARY="$PWD/artifacts/algorithm_framework_20261220/build_isolated/libds_algorithm_sim_native.so" python3 -B -m pytest -p no:cacheprovider -q -ra scripts/test_sim_algorithm_contracts.py scripts/test_sim_supervisor.py
```

- [x] 通过临时夹具运行真实空世界 Gazebo、ROS 2 launch、sim_supervisor 和 runner 退出流程。框架、记录器与试验由替身提供。试验返回 0 和 1 时均收到 `data: true`，launch 返回 0，无剩余进程组，原始 `shutdown_gate` 均返回空列表。临时证据位于 `/tmp/ds_nav_stop_check.gRjpigQw/empty_world_rc{0,1}/`。未做任务评分。
- [ ] 未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。

### Issues found

H09 时钟暂停完整复跑两次均在 Gazebo 初始化阶段报 `GLX X_GLXCreateContext BadValue`。沙箱没有 GPU 设备，主机权限请求未获批准，launch 对 Gazebo 强制指定 NVIDIA，外层 Mesa 设置未生效。日志保留在 `/tmp/ds_nav_stop_check.gRjpigQw/{h09_clock_pause_02,h09_clock_pause_software_03}/simulation.log`。未复跑 H05、H06 全程，原 H06 正向失败仍有效。

### Final result

PASS（代码范围、指定 pytest 和空世界关停验证）。完整场景复验受图形环境阻塞，不能据此认定 H05、H06、H09 顶层评分通过。

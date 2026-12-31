# RM 轮腿升级及双哨兵仿真改造记录

## User Intent
固定雷达安装，升级 F 模型和跟踪，完成双车裁判、对抗、调参前后对比及真实 Gazebo 闭环。禁止改实车、评测脚本、A–E 配置或放宽准入。

## Scope
仅源码树仿真模型、Profile F、独立裁判与策略、测试、证据。保留接手时已有轮腿工作区修改。

## Out of Scope
未动 start.bash、sentry1.yaml、install、src/navigation、src/perception/rog_map、原评测器及 25 项契约测试。未做实车/定位准入、官方协议复刻或 A–E 全场矩阵复跑。

## Explorer Findings
### Files inspected
原 executor.py、contracts.py、task_protocol.py、grid.py、plugins.py、F/机器人 YAML、RMUL PGM/SDF、普通路线清单、sim_command_gate.py、sim_wheel_legged_adapter.py 及原测试。
### Active logic path
每侧独立 Navigation → 隔离规划子进程 → 控制器 → CommandGate → F 双轮/双腿适配器或 B 全向速度代理 → Fortress。没有启动实车链。
### Data flow
独立分区，ROS_DOMAIN_ID=219、ROS_LOCALHOST_ONLY=1。Gazebo 真值里程计作为仿真 map 位姿，关节和 IMU 反馈进入门控；两端只共享时钟和比赛状态。不开渲染，不测雷达定位。
### Risk notes
原 F 在 corridor_exit 原地转向消耗轨迹时间，基线 27/30。Humble 不支持通配重映射，且图查询不自动重映射。早期试跑撤退时出现过 no_state_at_plan_acceptance。
### Recommended modification boundary
只在轮腿控制器分支调整时标；仿真进程内显式映射绝对话题、取消服务和图查询，控制 tick 接收不晚于仿真时钟的里程计。回退到原单车启动和 A–E 时不要运行对抗脚本。

## Modifier Changes
### Files changed
- `src/simulation_integration/wheel_legged_description/`：`models/wheel_legged_v1/model.sdf`、`urdf/wheel_legged_v1.urdf`、`bridge.yaml`、`README.md`。
- `src/simulation_integration/huananhu_sim_bridge/`：`scripts/sim_rm_referee.py`、`CMakeLists.txt`、`package.xml`。
- `src/algorithm_framework/ds_navigation_executor/`：`wheel_legged.py`、`plugins.py`；`config/algorithm_framework/profiles/f_wheel_legged_sim.yaml`。
- `scripts/`：`sim_arena_duel.py`、`sim_rm_arena_duel.py`、`sim_wheel_legged_benchmark.py`、`sim_wheel_legged_gazebo.py`、`test_sim_rm_arena.py`、`test_wheel_legged_navigation.py`；`.gitignore` 仅放行这两份测试。本记录和 artifacts 仍受原忽略规则约束。
### Key changes
底盘下置 Z/Y 云台、17/42 mm 共享外包络及四面装甲，原车体碰撞盒覆盖装甲。原四路桥接断言升级为精确六路名称。裁判以 50 ms 步长处理二维指令射线、装甲、热量、弹药、伤害、原地复活、据点和出生点回血。AI 正常射击要求视线畅通；验收另发开局遮挡探针。
### Behavior preserved
雷达相对 chassis 为 (0,0,+0.05) m，站立/收腿最高点 0.38/0.20 m。速度上限 0.20 m/s，低姿态倍率 0.45，横移严格为零。未改门控、轨迹租期、原停车和到点阈值。
### Behavior intentionally adjusted
F 加速度 0.25 → 0.28 m/s²，保留 1.5 m/s³ 限制；分配转向时间、平滑重定时 MINCO 并同步导数，前视 0.20/0.14 s，航向迟滞 0.60/0.25 rad，升降末段减速。
### Notes
复现时使用空输出目录，保持 `before.json` 冻结。使用现有 `artifacts/algorithm_framework_20261220/build_isolated/` 原生库；基线在调参前由 `sim_wheel_legged_benchmark.py --baseline` 采集。对抗程序自动隔离域和分区。

```bash
root=artifacts/algorithm_framework_20261220
out=$root/wheel_legged_acceptance
for case in ordinary tunnels modes; do python3 -B scripts/sim_wheel_legged_gazebo.py "$case" --output "$out/gazebo_${case}_02" || break; done
python3 -B scripts/sim_wheel_legged_benchmark.py --gazebo "$out"/gazebo_{ordinary,tunnels,modes}_02
python3 -B scripts/sim_rm_arena_duel.py --output "$root/rm_arena_duel_02"
python3 -B scripts/sim_rm_arena_duel.py --red B --red-spec huananhu_omni --output "$root/rm_arena_duel_mixed_02"
source install/local_setup.bash
export DS_ALGORITHM_TEST_LIBRARY="$PWD/$root/build_isolated/libds_algorithm_sim_native.so" ROS_LOG_DIR="$PWD/$out/pytest_ros" ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
python3 -B -m pytest -q -p no:cacheprovider scripts src/simulation_integration/huananhu_sim_bridge/{test,tests} --ignore=scripts/test_sim_tunnel.py
```

## Auditor Review
### Checks performed
- [x] 关键路径、Git diff、禁改路径、框架依赖字符串零命中、XML/YAML、`ign sdf -k`、`check_urdf`。
- [x] `wheel_legged_acceptance/targeted_tests.xml`：25 原契约 + 14 轮腿 + 9 新测试 = 48/48；`project_tests_final.xml` 项目仿真 244/244，零跳过。`test_sim_tunnel.py` 为顶层解析 --output 的运行工具，非 pytest；不含第三方供应商示例。
- [x] `wheel_legged_acceptance/acceptance_summary.json`：同地图、同原生库，理想运动学 10 条 × 3，27 → 30 成功，平均时间跟踪 RMSE 29.24 → 2.98 mm，平均终点 18.57 → 3.89 mm，平均 9.725 → 9.395 s，单隧道 67.2 → 57.4 s，无纵向越点。
- [x] 调后实体模型 `gazebo_{ordinary,tunnels,modes}_01/match_report.json`：连续 10/10，20 Hz 采样平均 RMSE 39.59 mm，平均/最大终点 8.93/26.27 mm，最大航向误差 0.55°。东西均约 0.498 m 预降，通道指令 ≤0.09 m/s，关节估算最小垂直余量 49.5 mm，恢复 0.380 m，监测车体接触 0。自动→手动反向→急停并持续注入手动命令，物理停车通过。
- [x] `rm_arena_duel_01/match_report.json`：26 s，42 个受检话题单发布者，蓝红各完成 flank、engage，红方撤退在到时取消。挡弹 2，命中 15:12，积分 387.85:300，剩余 HP 125:25，522 帧。`rm_arena_duel_mixed_01/match_report.json` F/B 也通过。两局四进程组均消失，返回码全 0。
- [x] 核对正式对局源文件哈希及汇总引用的原始报告哈希。验收汇总 SHA-256 `a4580c9e3939e3d5be47b3a09924be96a389cd148cd99535ba08dce397e677bb`，F/F 对局 `623314610b8e8ee47712362a4818aec7cf54d311fed4b3df98454cc000803125`。

### Issues found
首次项目测试 ROS 日志目录只读，保留 `project_tests.xml`；改用证据目录后通过。隧道额外规划余量栅格无路，按原逻辑回到正常安全栅格规划成功。调前后对比是运动学，Gazebo 仅调后；B 为速度代理；二维命中不依赖实际云台跟随误差，未模拟弹道下坠。未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。

### Final result
PASS（限定本次仿真及项目测试范围）。

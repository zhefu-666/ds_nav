# 12 月独立算法框架交接汇总

**普通导航 H05 通过，其他专项分别判断。** 12 月 2 日多次续测记录的是同一批测试的不同进度，不能累加样本数。原始数据入口在下方折叠记录中。

| 时间 | 进展与证据边界 |
|---|---|
| 2 日 | 早期矩阵中断后续跑，B–E 各完成 30/30，A 的显示环境和完整录制仍在核对。 |
| 3–10 日 | A–E 最终各 30/30，共 150/150。位置门槛 150 mm、航向 2.5°，另检查停车、碰撞、录包和退出。西隧道正向中断时距预设停车点约 0.19 m。 |
| 20 日 | [H06–H11 汇总及后续追加](20261220_algorithm_framework_h06_h11.md)中，H06 正向末段出现 outside_corridor。H08 两类用例统一哈希后顶层各 4/5。H09 定位丢失、规划超时、时钟暂停分别 3/3、3/3、2/3。 |
| 20 日后续 | [依赖与信号检查](20261220_h11_executor_h10_shutdown.md)有专项通过记录。[关停修补](20261220_gazebo_clean_stop.md)不能代替所有场景的同版复验。 |

查历史试验目录与哈希时优先看 [12 月 10 日交接](#20261210_project_progress_summary)。不直接沿用历史会话中的启动命令、授权或运行状态。

## 交接原文与证据

<a id="20261210_project_progress_summary"></a>
<details>
<summary>20261210_project_progress_summary.md</summary>

# ds_nav 单雷达独立导航仿真交接

核对日期为 2026-12-10。最新独立导航正式证据为 12 月 3 日归档的 H05 普通导航和西隧道正向中断记录。总体结论为 **`NEEDS_FIX`**。A–E 普通导航 **150/150** 已验收，当前版西隧道已有一次从接近到最终到点的完整闭环。剩余主要工作是西隧道同版双向重复、动态障碍释放后恢复、安全故障及回放、Nav2 依赖收尾和稳定 2 倍性能。

**接手后的第一项操作是复跑 B 组西隧道西向东整程。** 上次额度中断发生在即将驶出隧道时，任务已停控，且未遗留本次仿真进程。工作点从任务起点重新开始。H05 已通过，当前无需重跑普通导航。ROGMap 修复可先检查候选和既有证据，编译候选源包及重链接新宿主需单独获得明确许可。

## 接手即用

### 1. 确认环境和版本

- 使用 `/home/liu/ds_nav` 的 `simulation` 工作区、ROS 2 Humble 和已经建立的 `install/` 仿真 overlay。首轮使用既有隔离产物 `artifacts/algorithm_framework_20261130/native_matrix/libds_algorithm_sim_native.so`。运行器使用域 218、本机 DDS、独立 Gazebo partition 和仿真域锁。启动前确认域中无其他任务、录制空间充足、输出目录未使用。
- 用以下只读核对确认西隧道两个方向的运行清单一致，且当前文件哈希匹配。清单中的路径是原工作区绝对路径。换机器接手时，先按源路径对应到接手目录核对内容，原始清单保留归档。发现差异时记录具体文件，并按影响范围标记为新版本复验。

```bash
cd /home/liu/ds_nav
git status --short --branch
test -r /opt/ros/humble/setup.bash && test -r install/setup.bash
/usr/bin/python3 - <<'PY'
from hashlib import sha256
import json
from pathlib import Path

forward = Path('artifacts/algorithm_framework_20261203/b_west_forward_01/sha256.json')
reverse = Path('artifacts/algorithm_framework_20261202/b_west_reverse_01/sha256.json')
manifest = json.loads(forward.read_text())
if len(manifest) != 38 or manifest != json.loads(reverse.read_text()):
    raise SystemExit('Historic tunnel manifests differ')
changed = []
for name, expected in manifest.items():
    file = Path(name)
    if not file.is_file() or sha256(file.read_bytes()).hexdigest() != expected:
        changed.append(name)
if changed:
    raise SystemExit('Missing or changed files:\n' + '\n'.join(changed))
print('Tunnel manifests match the workspace (38 files)')
PY
```

### 2. 无运动预检并开始正向复跑

从仓库根目录执行下列预检。它会加载现有 B 组的 A*、MINCO、MPC 和冻结地图。应返回 `valid: true`，且预检输出目录仍不存在。`west_tunnel` 函数用于在同一 Bash 终端复用冻结参数。 [运行器](../../../scripts/sim_algorithm_run.py) · [双向场景](../../../config/algorithm_framework/profiles/west_tunnel_candidate.json) · [上次正向运行参数](../../../artifacts/algorithm_framework_20261203/b_west_forward_01/run.json)

```bash
west_tunnel() {
  local output=$1
  shift
  PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 \
    /usr/bin/python3 scripts/sim_algorithm_run.py \
    --profile config/algorithm_framework/profiles/b_static_sim.yaml \
    --cases config/algorithm_framework/profiles/b_static_development_cases.json \
    --library artifacts/algorithm_framework_20261130/native_matrix/libds_algorithm_sim_native.so \
    --domain 218 --pacing 0.4 --tunnel west --tunnel-passes 1 \
    --wheel-proportional-gain 1.0 --output "$output" "$@"
}

west_tunnel artifacts/algorithm_framework_handoff/b_west_forward_dry_run_20261210 \
  --tunnel-goal 0.15 3.2 0 --dry-run
```

通过预检并确认没有占用该域的任务后，使用新目录启动正向复跑。单次隧道任务的运行器试验等待上限为 3450 秒墙钟时间，启动和清理另计。正式轮次需要录包时给命令加 `--record-bag`，并核对 `assessment.json` 的录包完整性。已归档的正反向单次试验使用独立记录器取证。

```bash
handoff_run="artifacts/algorithm_framework_handoff/b_west_forward_$(date -u +%Y%m%dT%H%M%SZ)"
west_tunnel "$handoff_run" --tunnel-goal 0.15 3.2 0
```

正向闭环得到证据后继续补反向重复。反向的初始车体姿态和 IMU 位姿使用原冻结值。

```bash
west_tunnel "artifacts/algorithm_framework_handoff/b_west_reverse_$(date -u +%Y%m%dT%H%M%SZ)" \
  --tunnel-goal -4.8 3.5 0 --spawn-pose -0.3 3.5 0.08 0 \
  --initial-imu-pose -0.2442402809948698 3.336405309507516 0.278643863403111 0 0 0
```

### 3. 根据原始证据交付本轮

| 检查 | 通过条件及文件 |
| --- | --- |
| 版本 | `sha256.json` 与当前基线一致，冻结场景、速度、净空和接触门槛一致。已有运行的生成 SDF 显示滚轮 `proportional_gain=1.0`、`max_torque=1.2`，下轮核对实际加载值。 |
| 全程闭环 | `mission/result.json` 的接近、入口、穿越、离洞、重定位、导航恢复、到点全部完成。`mission/passage.json` 记录驶到对侧目标。 |
| 独立几何和停车 | `assessment.json` 为 `passed=true`、无失败原因，穿越最小侧隙 ≥2 mm、顶隙为正、CAD 样本有效、零禁止接触。保留 `trajectory.jsonl` 的独立真值及车体实际停稳的时段。 |
| 清理和证据 | `run.json` 无错误、残留进程组或关停升级，`shutdown.json` 的 `shutdown_clean=true`。如果录包，保留关闭后的 `rosbag/metadata.yaml` 和所有分片。 |

通过的目录交给 `scripts/sim_algorithm_tunnel_matrix.py --scenario config/algorithm_framework/profiles/west_tunnel_candidate.json --profile config/algorithm_framework/profiles/b_static_sim.yaml --output <新的汇总文件> <待汇总的运行目录>`。用同一份冻结清单统计各方向，汇总器要求每方向五次且从两侧起步均有完整任务。不可通行负例另存评分。中断或失败目录保留原样。 [汇总器](../../../scripts/sim_algorithm_tunnel_matrix.py) · [上次滚轮实测记录](../../../artifacts/algorithm_framework_20261203/b_west_forward_01/loaded_roller_sdf.json)

如果仍执行此次任务的 5% 额度停止条件，达到阈值后停止派发新场景，对正在运行的本次 `sim_algorithm_run.py` 使用 Ctrl-C 或向其发送 `SIGINT`，等待它完成停控、关闭录包和关停。交接更新应留下运行目录、最后完整阶段、停车和清理状态、失败原因以及下一条命令。中断后按原任务起点复跑。

## 跨机器移交清单

`docs/` 在当前仓库的 Git 忽略规则内。独立框架脚本、配置、隔离二进制和部分证据也尚未随基线提交发出。换机器时要同时移交这份 Markdown、当前工作区未提交的相关源文件、下表的本地产物及环境信息。接手方在新机器上重新做包前缀、库加载和哈希核对。 [仓库忽略规则](../../../.gitignore)

| 项目 | 必须能找到的内容 |
| --- | --- |
| 运行源码 | `scripts/sim_algorithm_*.py`、隧道任务与评分脚本、`src/algorithm_framework/ds_navigation_executor/`、`config/algorithm_framework/profiles/`，以及 38 项清单引用的仿真和导航共享文件。 |
| 模型与地图 | RMUL 2027 场地、车体与滚轮资源、导航地图 YAML/PGM、定位 PCD、仿真模型和参数。 |
| 可复用二进制 | ROS 2 Humble 版本、原 `install/` overlay 对应目录、`native_matrix/` 原生库和现有地图宿主。跨机器先校验依赖及 ABI。缺失或不兼容时按仓库规则取得构建许可。 |
| 验收证据 | 12 月 2 日、3 日的 H05 汇总、西隧道两个方向的完整运行目录、12 月 1 日 H08 失败用例与候选副本，以及历史建图、性能和 GUI 证据。 |
| 诊断与权限 | ROS 域、GPU/驱动与 Gazebo 版本、实际加载库哈希、历史失败与中断清单、构建许可范围以及新机器上可用的运行路径。 |

## 项目边界与版本

| 层次 | 当前实现与验收边界 |
| --- | --- |
| 既有 Gazebo 仿真 | RMUL 2027 场地、车体 CAD 碰撞、滚轮底盘、单雷达和 IMU、Point-LIO、GICP、原 Nav2/MINCO/MPC。11 月 29 日报告记录了该版东、西隧道、控制器、故障停车、建图和加速通过的范围。 |
| 实车式单雷达仿真 | `--vehicle-stack` 调用实车共用的单 MID-360 launch，选择 `sensor_source:=simulated`。Gazebo 提供 Livox 点云和 IMU，Point-LIO 与规划器进入同一组件容器，沿现有 Nav2/MINCO/MPC 和仿真速度闸门控制底盘。11 月 30 日实测连续两目标到点、零禁止接触、无强制退出，按该批次 300 mm 位置门槛通过。 |
| 独立插件仿真 | 单雷达定位、场地、底盘和执行闸门继续由仿真提供。独立执行器管理任务、地图版本、轨迹和控制，可选择五组算法。普通导航使用冻结静态地图，实时障碍用例单独启用独立 ROGMap 宿主。Gazebo 真值供独立评分。 |
| 实车 | 原仓库有硬件雷达、实车建图和先验地图导航入口。新框架的批准范围为隔离仿真，板端构建、真实雷达与底盘联调、串口和实车运动属于后续单独准入。双雷达接入也在本次单雷达范围之外。 |

[原仿真通过范围](../2026-11/20261129_simulation_summary.md) · [单雷达接入记录](../2026-11/20261130_single_lidar_vehicle_simulation.md) · [独立运行入口](../../../scripts/sim_algorithm_run.py) · [实车导航入口](../../../scripts/real_robot.bash)

本地 `simulation` 和本地记录的 `origin/simulation` 均指向 `9ebb91794a7192d16b68c1ce7e48d3bba287074e`，提交标题为“仿真可完整验收”。独立框架和后续验收证据位于包含未提交文件的本地工作区。本报告复核的是实际运行清单与工作区文件，Git 提交仅标识仓库基线。核对时未发现正在运行的 Gazebo、RViz 或独立仿真任务。场地和先验地图可从以下源文件定位。

[场景配置](../../../src/simulation_integration/huananhu_sim_bringup/config/world.yaml) · [场地 STL](../../../src/simulation_integration/huananhu_sim_resources/models/rmul_2027/meshes/rmul_2027.stl) · [二维导航地图](../../../src/simulation_integration/huananhu_sim_bringup/maps/rmul_2027.yaml) · [GICP 先验点云来源](../../../src/simulation_integration/huananhu_sim_bringup/maps/prior_map_manifest.json)

## 已取得的验收结果

### H05 普通导航 `PASS`

五组各跑 10 条冻结路线、每条 3 次，包含直行、转向、原地调整航向、横移、倒车和走廊脱离。核对了 15 轮、每轮 33 项输入哈希，均匹配当前工作区。独立到点门槛为位置 ≤150 mm、航向 ≤2.5°，同时检查实际停车、禁止接触、必需录包和关停。规划耗时为本批试验的最大墙钟耗时。

| 组别 | 搜索、轨迹、控制 | 通过 | 最大位置误差 | 最大航向误差 | 最大规划耗时 |
| --- | --- | ---: | ---: | ---: | ---: |
| A | SMAC、MINCO、显式时间 MPC | 30/30 | 72.28 mm | 1.407° | 10.19 ms |
| B | A*、MINCO、显式时间 MPC | 30/30 | 57.64 mm | 1.326° | 10.30 ms |
| C | Kastar 搜索、MINCO、显式时间 MPC | 30/30 | 67.51 mm | 1.412° | 30.26 ms |
| D | Kastar 原生时间轨迹、显式时间 MPC | 30/30 | 74.52 mm | 1.563° | 12.32 ms |
| E | SMAC、MINCO、全向前馈反馈控制 | 30/30 | 57.19 mm | 1.373° | 10.56 ms |

A 组通过批次使用独立显示，实测 Gazebo 加载 NVIDIA GLX 和包内 Ogre。此前桌面显示下 A 组 18/30、B 组 26/30 的批次仍保留。原生 Gazebo 时钟曾出现约 1.955 秒的消息空窗，故障批次触发健康门限后完成物理停车。A 组独立显示复验三轮自仿真第 10 秒起未观测到 ≥0.30 秒的源时钟间隔，桌面环境停顿的具体阻塞调用仍待定位。

[H05 汇总](../../../artifacts/algorithm_framework_20261203/h05_all_profiles.json) · [原生时钟取证](HANDOFF.md#20261202_algorithm_framework_resume_02) · [A 组独立显示评分](../../../artifacts/algorithm_framework_20261203/a_display_01.json)

### 控制器修补与 32 层建图

- **控制器修补已有实际加载证据。** 既有仿真原地小角度及连续 15 目标通过，归档记录的控制器库 SHA-256 为 `403e0708312ff4671800cd555ca81e9439f69d4551ac42b527dbd81a25ed1cb8`。12 月 2 日两轮加速复验的端点均为 15/15，首轮进程映射确认同一库。新框架 A–E 的显式时间和控制器结果见 H05，旧 MPC 兼容闭环见待验 H03。[修补验收](../2026-11/20261129_simulation_summary.md) · [运行时加载库](../../../artifacts/algorithm_framework_20261202/navigation_15_cuda_current/loaded_controller.json)
- **32 层建图、保存、重载功能闭环通过。** 运行时查到 32 层，建图中完成 4 个目标，最大位置误差 38.85 mm、最大航向误差 2.44°，零禁止接触。保存阶段接受 35 帧点云和 28 张栅格。新进程按哈希加载 PCD、YAML、PGM，GICP 重定位成功，闸门处于 `disabled`。评分覆盖本地坐标和功能闭环，全场绝对测绘精度未测。[层数读回](../../../artifacts/algorithm_framework_20261202/mapping_32_current/runtime_scan_lines.json) · [建图评分](../../../artifacts/algorithm_framework_20261202/mapping_32_current/mapping_assessment.json) · [保存文件清单](../../../artifacts/algorithm_framework_20261202/mapping_32_current/saved_map/manifest.json) · [重载评分](../../../artifacts/algorithm_framework_20261202/mapping_32_reload_current/reload_assessment.json)
- **关停有明确通过范围。** 最新普通导航 15 轮、西隧道反向整程和正向中断均有正常关闭证据。旧常规 GUI 配置曾通过有序退出，历史动态障碍开发试验曾因 Gazebo 升级至强制退出而判失败。当前应随 GUI、动态障碍和故障用例继续记录物理停车、录包关闭、关停信号及残留实例。[西隧道正向关停](../../../artifacts/algorithm_framework_20261203/b_west_forward_01/shutdown.json) · [旧 GUI 通过记录](../2026-11/20261129_simulation_summary.md) · [动态障碍强制退出记录](../2026-11/20261130_algorithm_framework_matrix.md)

## 独立架构验收完成度

台阶已按确认移出正式矩阵，H07 不计为待完成项。按一座指定隧道模板，五组正常场景要求普通导航 150 次、隧道 50 次、动态障碍 50 次。故障、负例、兼容回归、冷启动和最终独立性另有判据。[现行 v1.1 验收矩阵](../../../architecture/algorithm_plugins/03_HUMAN_ACCEPTANCE.md)

| 验收项 | 当前证据 | 剩余完成条件 |
| --- | --- | --- |
| H00 隔离及来源 | 实测本机隔离 ROS 域和 Gazebo partition，记录库及输入哈希，控制链只保留一个自动速度来源和一个执行发布者。 | 最终候选交付时复核原入口、原运行包路径、共享代码影响、保底启动与切回。 |
| H01 配置与插件 | A–E 已实际加载运行，离线影子候选 50/50。已验证非法插件、重复用例 ID、缺少独立地图宿主的拒绝。 | 补私人输入 schema、frame、能力不匹配等负例，并核对未授权执行时闸门禁动。 |
| H02 地图与坐标 | C 已走 Kastar 几何前端加 MINCO，D 已走 Kastar 原生时间，已有固定查询与轨迹复算证据。 | 完成非零原点与旋转、未知和边界语义的等价对照，以及运行中切图后旧轨迹失效。 |
| H03 兼容与时间 | 同一隔离 MPC 求解器已比较显式时间与按旧源码复现的最近点参考，覆盖延迟、不均匀采样和原地转向。 | 跑实际旧插件和兼容适配的闭环对照，再做时间异常和世代切换验证。 |
| H04 预算与续行 | 已有 B 组运动中替换超时、旧轨迹条件续行、执行零速和物理停车的开发证据。契约检查合计 15 项通过。 | 在运行证据中补齐连续失败、旧轨迹无效、晚到结果、worker 卡死和有界回收。规划总预算 80 ms，控制目标 20 Hz，允许续行自首次失败起最多 0.2 秒。 |
| H05 普通导航 | **五组共 150/150，通过。** | 后续依赖或算法变更按实际影响范围复验。 |
| H06 隧道 | **B 组当前版本 1/10。** 东向西完成接近、对齐、穿越、离洞、GICP 重定位、导航恢复和最终到点。29,467 个 CAD 有效样本，最小侧隙 2.512 mm、顶隙 4.498 mm，零禁止接触，终点 12.04 mm、约 1.15°，独立观察停车 1.229 仿真秒。西向东与反向的 38 项清单和生成 SDF 一致，因额度在 `x≈−0.990 m` 停机，距预设出口停车点约 0.19 m。旧版西向东另有一次完整通过。 | 当前版西向东重跑整程，沿用原滚轮模型、0.04 m/s 穿越上限、2 mm 最小侧隙及零禁止接触。再完成每组双向各 5 次和不可通行包络负例，记录姿态及控制参数恢复。 |
| H08 动态障碍 | B 组已测的横穿和堵路释放均未恢复到点。车辆安全等待和超时停车有效。离线投影显示障碍离开后无即时新占据，但残留 130 个粗格。源码候选验证了旧衰减可能在 `UNKNOWN` 提前停止这一机制，候选目前是隔离源码和离线算术检查。 | 候选构建与重链接获单独明确许可后，确认地图宿主实际链接候选库，再用同一夹具复验清图、重规划、到点和关停。静态障碍和正常未知区域的语义必须保持。正式矩阵每组横穿 5 次、堵路释放 5 次。 |
| H09 异常矩阵 | B 组有运动中规划超时、时钟暂停和个别停控开发证据。历史版本也有运动取消和 Point-LIO 退出停车。 | 同版补每种适用故障 3 次。每组覆盖取消、超时、异常退出。补控制器失联、worker 卡死、定位掉线、时钟回退与重置、切图、抢占、人工接管和录包故障。每次同时判定逻辑撤销和物理停车。 |
| H10 回放与清理 | 已有隔离录包、独立评分、静态轨迹复算和有界关停。 | 用已关闭 bag 重建实时地图、私人输入、时钟和任务事件，复算关键状态与停车。验证缺主题或未关闭的录包会被拒绝。 |
| H11 最终独立性 | 反向隧道运行图有 14 个节点，未启动 Nav2 导航宿主。`/sim/auto_cmd_vel` 只有独立执行器发布，`/sim/actuator_cmd_vel` 只有速度闸门发布。仍查到 Nav2 Action 消息、SMAC 和地图宿主构建依赖。 | 收尾任务接口、地图/到点/进度等必要职责和传递依赖。核对运行图、构建声明及实际库，复验受影响的 A–E 场景。 |

[H06 当前汇总](../../../artifacts/algorithm_framework_20261202/b_h06_current_partial.json) · [反向评分](../../../artifacts/algorithm_framework_20261202/b_west_reverse_01/assessment.json) · [正向阶段记录](../../../artifacts/algorithm_framework_20261203/b_west_forward_01/mission/result.json) · [H08 失败汇总](../../../artifacts/algorithm_framework_20261202/b_h08_known_failures_02.json) · [ROGMap 候选差异](../../../artifacts/algorithm_framework_20261201/rog_decay_candidate/decay_candidate.diff) · [H11 依赖审计](../../../artifacts/algorithm_framework_20261202/h11_dependency_audit.json)

[离线影子候选](../../../artifacts/algorithm_framework_20261202/h01_shadow_frozen_routes.json) · [MPC 参考对照](../../../artifacts/algorithm_framework_20261202/h03_reference_fixture_02.json) · [规划超时评分](../../../artifacts/algorithm_framework_20261201/b_replan_timeout_bag_03/assessment.json) · [时钟暂停评分](../../../artifacts/algorithm_framework_20261201/b_clock_pause_01/assessment.json) · [实测运行图](../../../artifacts/algorithm_framework_20261202/b_west_reverse_01/ros_graph_settled.json)

### 性能与 CUDA 专项 `NEEDS_FIX`

NVIDIA 图形渲染和 CUDA CAD 自过滤有实际加载及运行记录。当前基线两轮 15 个连续目标均到点，运动倍率第一轮平均 **2.074×**、最低连续 5 秒窗 **1.997×**，第二轮平均 **1.985×**、最低窗 **1.914×**。正式判据为平均和每个连续 5 秒窗口均 ≥2.0，两轮均未通过。历史另一配置曾达平均 2.086×、最低窗 2.028×。CUDA 证据覆盖 CAD 自过滤，其他 CPU 算法的迁移与性能收益待验证。

[首轮评分](../../../artifacts/algorithm_framework_20261202/navigation_15_cuda_current/navigation_2x_assessment.json) · [第二轮评分](../../../artifacts/algorithm_framework_20261202/navigation_15_cuda_current_repeat/navigation_2x_assessment.json) · [旧配置哈希差异及性能](../../../artifacts/algorithm_framework_20261202/legacy_baseline_evidence_audit.json)

## 下一次接续优先级

1. **先完成当前 B 组西隧道正向整程。** 复用已核对的场景、滚轮、库和阈值，用新运行目录从正常起点重跑。验收一直到出口停车、参数恢复、GICP 重定位、自动导航恢复、最终到点与退出。成功后完成 B 的双向重复和负例，再收齐其余适用组。保留旧失败、中断和旧版本证据。
2. **随后闭环动态障碍释放。** 候选源码在 `artifacts/algorithm_framework_20261201/rog_decay_candidate/source/rog_map`。单独获得明确许可后，在隔离目录构建候选源包，将候选安装的 `rog_map_DIR` 指向重链接的 `ds_algorithm_sim_map_host`，并核对宿主的 `link.txt` 及运行产物哈希。以 B 组运行器指定 `--live-map --record-bag --map-host <候选宿主路径>`，分别指定原横穿与堵路释放 `--cases`，保留障碍输入、投影和融合地图、独立停车、地图清除、重规划及到点证据。首批两类均通过后扩展到 H08 正式重复。 [横穿配置](../../../config/algorithm_framework/profiles/live_crossing_development_case.json) · [堵路释放配置](../../../config/algorithm_framework/profiles/live_obstacle_development_case.json) · [H08 汇总器](../../../scripts/sim_algorithm_dynamic_matrix.py)
3. **补齐框架故障、时间和复现证据。** 优先验证运动中取消、定位与控制器退出、超时和晚到轨迹、仿真暂停及回退。完成 H03 兼容闭环，依冻结条件完成 H04/H09，再从实际 bag 完成实时场景回放和异常数据拒绝。当前分阶段验收与关停证据随 run 保存。
4. **收尾 Nav2 依赖，固定最终版本。** 补齐 H11 的任务和地图职责。最终候选冻结后更新统一的源码、模型、地图和库哈希，重跑依赖变更影响的场景。若相关入口共用源码有修改，同时复验原入口与启动切回。
5. **复验当前版本稳定 2 倍和图形退出。** 先区分 Gazebo/显示时钟抖动与传感器、规划、控制计算的时间开销，再在相同运动精度、停车、接触判据下复测 15 连续目标。随同版本 GUI 运行核对退出顺序、停止时延、录包关闭和进程清理。

提交最终验收时，结果应可追到版本、场景和参数哈希、每次尝试的原始数据、物理评分和关停记录。项目正式收录以独立仿真各项适用硬门槛通过为准。实车准入另行验收。

## 下一轮交接更新字段

| 字段 | 填写内容 |
| --- | --- |
| 续测版本 | 工作区提交、实际执行库哈希、冻结场景和 profile 路径，其他有变化的文件。 |
| 已完成与分母 | 已尝试、通过、失败、中断各自计数，按算法组、方向和用例记录正式分母。 |
| 最近一次运行 | run 目录、最后完成阶段、独立净空与停车、关停与录包状态。 |
| 未通过原因 | 失败评分或中断日志、复现条件、当前假设及已核实的事实。 |
| 下一步 | 首个可执行命令、产物路径、完成条件、缺失资源或需明确授权的构建范围。 |

## 本次核对记录

原进度审计核查了工作区和分支、现行验收矩阵、15 轮 H05 评分与每轮 33 项文件哈希、两轮性能评分、32 层建图重载和历史审计。整理交接时再次核对了西隧道两个方向各 38 项哈希，并实测正向入口 `--dry-run` 成功加载 B 组插件和冻结地图。此次仅更新本文，未启动 Gazebo 或 ROS 任务。未执行构建，遵守 `AGENTS.md` 对未获明确许可的构建限制。

**Final Result `NEEDS_FIX`**

</details>

<a id="20261203_algorithm_framework_resume"></a>
<details>
<summary>20261203_algorithm_framework_resume.md</summary>

# 独立导航仿真接续复验

## 用户目标与范围

接续现行 v1.1 验收，用冻结地图、模型、速度、停车和接触判据验证 A–E 及西隧道。台阶已撤出矩阵。仿真使用本机独立 ROS 域与 Gazebo 分区。[上一轮交接](HANDOFF.md#20261202_algorithm_framework_resume_02)

## 版本与复验入口

- 按当前工作区重新计算已通过的 B–E 代表运行的 33 项清单哈希，以及西隧道反向整程的 38 项清单哈希，全部匹配。
- 使用已验证的私有显示启动器与同一 NVIDIA GLX、包内 Ogre、ROS 参数、冻结 A 组配置重跑。旁路记录 Gazebo 实际映射的图形库、实例显示号、原生时钟源时间及接收时间。旧失败证据保留。[源时钟与图形库记录](../../../artifacts/algorithm_framework_20261203/gazebo_source_clock.jsonl) · [旁路脚本](../../../artifacts/algorithm_framework_20261203/trace_private_clock.py)
- 复用现有隔离原生库。ROGMap 候选新增构建仍需明确许可。

## 普通导航验收

A 组私有显示三轮均通过，共 30/30。最大位置误差 72.28 mm、航向误差 1.407°，规划管线最大墙钟 10.19 ms。三轮均实测 NVIDIA GLX 与包内 Ogre。每轮从 10 仿真秒后未观测到 0.30 秒及以上的原生时钟间隔。退出后私有套接字已释放。保留此前桌面显示批次的停顿与 18/30 记录。[A 组评分](../../../artifacts/algorithm_framework_20261203/a_matrix_01/a_assessment.json) · [关停证据](../../../artifacts/algorithm_framework_20261203/a_display_01.json)

复核 A–E 共 15 轮的全部运行哈希、独立停车、接触、录包及关停。五组各 30/30，普通导航 H05 合计 150/150 通过。A 的运行条件使用私有显示，其他四组沿用已评分的原 NVIDIA 环境。[H05 总表](../../../artifacts/algorithm_framework_20261203/h05_all_profiles.json)

## 西隧道同版本整程

正向运行与已通过的反向运行的 38 项清单完全相同。生成的底盘 SDF 也具有相同哈希，滚轮比例增益实际为 1.0，最大扭矩 1.2，穿越速度上限沿用 0.04 m/s。正向接近和入口对齐已完成，穿越按独立真值与 CAD 门槛记录。[正向运行](../../../artifacts/algorithm_framework_20261203/b_west_forward_01) · [反向评分](../../../artifacts/algorithm_framework_20261202/b_west_reverse_01/assessment.json)

## 额度到 5% 时的交接

总体 `NEEDS_FIX`，普通导航 H05 已通过。西隧道正向在仿真时间约 719.6 秒、独立真值 x 约 −0.990 m 时因额度停机，距预设出口停车点 x＝−0.80 m 约 0.19 m。保留接近、入口、穿越原始数据与停控证据，本次正向计为中断。未出现关停升级，无残留实例。续测应从新的正向任务目录完整重跑，随后补齐双向各五段与负例。H08 的候选构建授权、H09 故障重复、H11 依赖和稳定 2 倍尚待闭环。

[阶段结果](../../../artifacts/algorithm_framework_20261203/b_west_forward_01/mission/result.json) · [关停](../../../artifacts/algorithm_framework_20261203/b_west_forward_01/shutdown.json)

</details>

<a id="20261202_algorithm_framework_resume_02"></a>
<details>
<summary>20261202_algorithm_framework_resume_02.md</summary>

# 独立导航仿真接续复验

## 用户目标与范围

接续现行 v1.1 矩阵，在冻结地图、模型、速度、停车和接触判据下收集独立仿真证据。台阶已从矩阵撤销。Gazebo 与 ROS DDS 均在本机隔离实例运行。上轮中断与失败证据保留。[上一轮交接](HANDOFF.md#20261202_algorithm_framework_resume)

## 已完成的检查

- C 组中断后的第三轮使用新目录。从前两轮清单核对 33 项哈希与当前输入完全相同。三轮合计 30/30，最大独立位置误差 67.51 mm、航向误差 1.412°，规划管线最大墙钟 30.26 ms。停止、接触、bag 核心主题和独立关停检查通过。补测 10 条轨迹也全部按原始清单复算一致。[C 组汇总](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_02/c_assessment.json) · [补测复算](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_02/c_03/static_trajectory_replay.json)
- A 组两次既有停顿仍保留原始失败。第二次倒车运行的停顿从 03:51:49.379 开始，系统同时段记录桌面应用启动；另一次停顿恢复附近有窗口系统事件。时间相关性用于确定采样方向。新增只读旁路从 Gazebo 原生 `/clock` 保留源时间与接收墙钟，越过 0.30 秒间隔时捕获该次仿真进程线程和主机压力数据，可与 ROS 控制 tick 及 bag 交叉核对。[源时钟旁路](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_02/trace_gazebo_clock.py) · [旁路原始记录](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_02/gazebo_source_clock.jsonl)

## 状态

总体 `NEEDS_FIX`。隔离 ROGMap 候选仍等待明确构建授权。

## Gazebo 源时钟取证与隔离显示复验入口

- D 组第二轮在一个目标完成后的停车间隔观测到 Gazebo 原生源时间跳过 1.955285 秒，对应接收间隔 1.955518 秒，仿真时间只推进 1 ms。1.955 秒后下一原生消息正常发布。该轮保持物理停车并最终通过 10/10。窗口系统事件与恢复时刻相近，目前证据将停顿定位到 Gazebo 时钟源这一侧，具体阻塞调用仍未证实。[原生时钟记录](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_02/gazebo_source_clock.jsonl) · [D 第二轮评分](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_02/d_e/d_02/assessment.json)
- 新增本地私有显示启动器。Xvfb 只解包到产物目录，包按系统 APT 索引 SHA-256 核对，实例仅监听认证本地套接字。GLX 预检选择实际 RTX 4070；原 Gazebo 入口及包内 Ogre 库继续使用。以独立 A 矩阵复验这个运行条件的效果。[启动器](../../../scripts/sim_algorithm_private_display.py) · [NVIDIA 预检](../../../artifacts/algorithm_framework_20261202/private_display_probe/wrapper_preflight.json)

## 复验与接续信息

- D 组同版本 30/30，停车、接触、录包和独立关停通过。30 条原生时间轨迹复算一致。[D 组汇总](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_02/d_e/d_assessment.json)
- A 待在私有显示上重跑独立三轮。将 `--groups A --record-bag` 继续传给原矩阵运行器。私有显示命令示例见下，运行后核对三轮 `/proc` 中实际 Gazebo 加载的 NVIDIA GLX、原生时钟、停车、接触和清理证据。

```bash
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 \
  scripts/sim_algorithm_private_display.py \
  --xvfb artifacts/algorithm_framework_20261202/private_display_probe/extracted/usr/bin/Xvfb \
  --evidence artifacts/algorithm_framework_20261202/private_display_probe/a_display_01.json -- \
  /usr/bin/python3 scripts/sim_algorithm_ordinary_run.py --groups A --record-bag \
  --library artifacts/algorithm_framework_20261130/native_matrix/libds_algorithm_sim_native.so \
  --output artifacts/algorithm_framework_20261202/private_display_probe/a_matrix_01
```

- 正向西隧道已确认与反向整程的 38 项源和库哈希一致，`--dry-run` 通过。同版本实际正向以及双向各五段、负例、H08 动态恢复、H11 依赖和稳定 2 倍仍待验收。
- H09 四用例短序列包含取消、规划替换超时、时钟暂停、Point-LIO 退出。停机与录制判据沿用现有定义，目前通过 dry-run。[序列配置](../../../config/algorithm_framework/profiles/safety_fault_sequence_development_cases.json)

## 额度到 5% 时的交接

B、C、D、E 普通导航各 30/30。D、E 同批完整通过。A 私有显示第一轮已经确认 Gazebo 实际加载包内 Ogre 与 NVIDIA GLX 580.196.11，预算中断发生在正式录包和目标试验之前。本轮启动过的仿真全部正常退出，无升级信号或残留，私有显示套接字已释放。续测 A 时把示例中的证据和输出目录都换成新名字。

[本批 D/E 总表](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_02/d_e/summary.json) · [A 实际渲染库](../../../artifacts/algorithm_framework_20261202/private_display_probe/a_matrix_01/a_01/active_rendering.json) · [显示关停](../../../artifacts/algorithm_framework_20261202/private_display_probe/a_display_01.json)

</details>

<a id="20261202_algorithm_framework_resume"></a>
<details>
<summary>20261202_algorithm_framework_resume.md</summary>

# 独立导航仿真复验记录

## 用户目标

接续独立导航框架 v1.1 的仿真验收，以当前运行证据为准。普通导航、已知隧道、动态障碍及异常矩阵沿用现行口径。台阶已撤出矩阵。

## 范围

在独立 Gazebo partition 和本机 ROS 域复验。现有实车入口、源库和比赛参数继续作为基线。

## 调查与实现

- 核对 12 月 2 日交接的 B 组首轮，10/10 通过，冻结清单中的全部输入在当前工作区仍匹配。第二轮前六项通过。绕角途中仿真时钟出现 1.95 秒墙钟停顿，真值、关节、IMU 同时停发，执行器以 `unhealthy_control_input` 撤销任务并通过物理停车评分。当时主机窗口系统也报告约 1.8 秒的定时器延迟。第二轮按失败保留，健康门槛继续有效。[时钟与传感器证据](../../../artifacts/algorithm_framework_20261201/b_ordinary_stop_verify_02/clock_stall_diagnosis.json) · [主机相关时间窗](../../../artifacts/algorithm_framework_20261201/b_ordinary_stop_verify_02/clock_stall_host_correlation.json) · [第二轮评分](../../../artifacts/algorithm_framework_20261201/b_ordinary_stop_verify_02/assessment.json)
- 新增西隧道双向冻结场景、H06 汇总。仅计来自完整接近、入口、穿越、退出、重定位、导航恢复、到点和关停任务的有效穿越；可读取按方向交替的组合任务。每方向五次，有两侧完整任务证据，混合版本及重复目录拒绝计入通过。历史西向东单次记录可识别为 1/10。[冻结场景](../../../config/algorithm_framework/profiles/west_tunnel_candidate.json) · [汇总脚本](../../../scripts/sim_algorithm_tunnel_matrix.py) · [历史单向汇总](../../../artifacts/algorithm_framework_20261202/b_h06_previous_one_mission.json)
- 实际隔离 MPC 求解器上对比显式时间和按旧源码复现的最近点参考序列。匀速同步情况下两者一致，0.5 秒跟踪滞后导致参考差 60 mm，非均匀采样有 1.7 mm 差异，原地转向的参考角度差 0.17 rad。该证据覆盖参考构建与同一求解器，旧插件闭环兼容回归仍待验证。[对比脚本](../../../scripts/sim_algorithm_mpc_reference_compare.py) · [固定输入结果](../../../artifacts/algorithm_framework_20261202/h03_reference_fixture_02.json)
- 读取旧配置的 32 层建图、保存重载、2.0 倍速和 15 目标控制器评分。历史都有通过证据，当前活动入口与各自清单存在差异。记录匹配结果供选择复验，当前分项仍需有效证据。[历史结果及差异](../../../artifacts/algorithm_framework_20261202/legacy_baseline_evidence_audit.json)
- H11 依赖检查发现独立执行器仍导入 Nav2 Action 消息，原生搜索和地图宿主的构建声明也仍有 Nav2 依赖。运行时导航宿主和接口依赖各自按实际证据验收。[依赖审计](../../../artifacts/algorithm_framework_20261202/h11_dependency_audit.json)
- B 组第三轮 10/10，第一轮、第二轮、第三轮分别 10、6、10。正式分母为 30，H05 这一批次 26/30。第二轮所生成的七条轨迹按同哈希复算一致，导致任务终止的安全停车仍作为失败。[三轮聚合](../../../artifacts/algorithm_framework_20261202/b_h05_stop_verify_first_series.json) · [第二轮轨迹复算](../../../artifacts/algorithm_framework_20261201/b_ordinary_stop_verify_02/static_trajectory_replay.json)
- 新增静态多候选运行器，在同一地图、同样的 10 组冻结起终点、五组真实插件上验证 50/50 条候选轨迹。候选受公开轨迹契约约束，运行过程中无 ROS 发布。本分项只覆盖离线并行候选。[运行器](../../../scripts/sim_algorithm_shadow.py) · [50 条候选](../../../artifacts/algorithm_framework_20261202/h01_shadow_frozen_routes.json)
- H08 新增横穿与堵路释放分别计数的汇总。两类均要求五次独立试验、同一地图宿主与参数、正常关闭的必需录包、独立等待和停车。已用之前的两条失败证据复查拒绝分支。[汇总脚本](../../../scripts/sim_algorithm_dynamic_matrix.py) · [既有失败复查](../../../artifacts/algorithm_framework_20261202/b_h08_known_failures_02.json)
- 西隧道反向运行中实测 ROS 图含 14 个节点，未发现 Nav2 导航宿主。独立执行器是唯一自动速度发布者，仿真闸门是唯一执行速度发布者，真值只进入记录器。[现场 ROS 图](../../../artifacts/algorithm_framework_20261202/b_west_reverse_01/ros_graph_settled.json)
- 西隧道反向已完成接近、入口对齐、穿越、退出、重定位、导航恢复和到点。输入 SDF 的滚轮比例增益为 1.0。29,467 个 CAD 样本均有效，最小侧隙 2.512 mm、最小顶隙 4.498 mm，无禁止接触，终点误差 12.04 mm、1.15°。关停无升级与进程残留，接近、收尾两条轨迹按版本复算一致。当前版定向证据为东向西 1/5，西向东旧版记录保留原判定。[反向评分](../../../artifacts/algorithm_framework_20261202/b_west_reverse_01/assessment.json) · [复算](../../../artifacts/algorithm_framework_20261202/b_west_reverse_01/static_trajectory_replay.json) · [不同版本拒绝混算](../../../artifacts/algorithm_framework_20261202/b_h06_mixed_rejection.json)
- 新补轨迹到期停令、车体漂出位置范围、截止期限以及时钟回退后丢弃旧世代计划的单元回归。当前共 15 项通过。[契约检查](../../../artifacts/algorithm_framework_20261202/current_contracts_03.log)
- 反向任务最终到点后的 1.229 仿真秒内有 60 个独立真值样本，位置、航向和执行速度均保持静止。[最终停车观测](../../../artifacts/algorithm_framework_20261202/b_west_reverse_01/terminal_rest_observation.json)
- 以实际 dry-run 测试未知插件、重复用例 ID、缺独立实时地图宿主。三种配置均返回非零，无输出目录由试验启动。[负例结果](../../../artifacts/algorithm_framework_20261202/h01_negative_dry_run.json)
- 新一批由串行矩阵运行器完成 B 组三轮复验，同哈希 30/30。独立真值最大位置误差 57.64 mm、最大航向误差 1.326°，规划管线最大墙钟 10.30 ms。各轮停车和接触检查通过，核心 bag 主题齐全，所有 30 条静态轨迹复算一致。此前 26/30 批次保留。[串行运行器](../../../scripts/sim_algorithm_ordinary_run.py) · [B 组聚合](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_01/b_assessment.json)
- A 组三轮 18/30。第二轮 `reverse_return` 的仿真时钟停顿 1.95 秒，独立真值、IMU 和关节数据同步停发，定位失效后撤销。第三轮 `straight_start` 的时钟停顿 2.00 秒，bag 显示闸门从 `active` 切到 `tilt_or_sensor_stale`，随后进入 `disabled`。两次停机的碰撞与物理停车检验均通过。停顿起因仍待定位。[A 组聚合](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_01/a_assessment.json) · [第二轮 bag](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_01/a_02/bag_health_at_failure.json) · [第三轮 bag](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_01/a_03/bag_health_at_failure.json)

## 检查

- 当前基线单雷达运行时读取为 32 层。在建图模式下完成原四个目标，最大真值位置误差 38.85 mm、最大航向误差 2.44°，无禁止接触。保存阶段接受 35 帧点云、28 张栅格。独立新实例按相同校验值加载 PCD、YAML 和 PGM，GICP 为 `localized`、LIO 为 `lio_fresh`、闸门为 `disabled`，建图和重载均正常退出。地图验收范围为本地坐标规约及功能闭环。[32 层读回](../../../artifacts/algorithm_framework_20261202/mapping_32_current/runtime_scan_lines.json) · [建图评分](../../../artifacts/algorithm_framework_20261202/mapping_32_current/mapping_assessment.json) · [地图包](../../../artifacts/algorithm_framework_20261202/mapping_32_current/saved_map/manifest.json) · [重载评分](../../../artifacts/algorithm_framework_20261202/mapping_32_reload_current/reload_assessment.json)
- 当前基线 CUDA 加速首轮，日志确认实际启用 CUDA CAD。15/15 个目标端点通过，最大位置/航向误差 123.48 mm/1.60°。运动段平均 2.074 倍，但 11 个连续 5 秒窗口中的最低值为 1.9966 倍，按既定稳定 2 倍判据仍为 `NEEDS_FIX`。首轮证据保留，同启动参数复验。[首轮评分](../../../artifacts/algorithm_framework_20261202/navigation_15_cuda_current/navigation_2x_assessment.json)
- CUDA 原参数第二轮同样完成 15/15 个端点并正常关闭，平均 1.985 倍，最低 1.914，未满足倍率门槛。两轮源清单和加载的控制器库均可追查。[第二轮评分](../../../artifacts/algorithm_framework_20261202/navigation_15_cuda_current_repeat/navigation_2x_assessment.json)

继续使用已授权构建的隔离原生库。新增 ROGMap 源库候选仍等待明确构建授权。

## 结论

总体状态 `NEEDS_FIX`。

## 接续信息

- 普通矩阵保留原批次与每轮原始文件。B 已通过，A 仍需处理仿真时钟停顿并重验。C–E 按 `ordinary_matrix_bag_01` 中已生成的结果与最终 `summary.json` 判断。继续用 `scripts/sim_algorithm_ordinary_run.py --groups <待验组> --record-bag --library artifacts/algorithm_framework_20261130/native_matrix/libds_algorithm_sim_native.so --output <新目录>`，保持位置 0.15 m、航向 2.5°、物理停车及接触门槛。
- 西隧道同版本下一方向先执行 `scripts/sim_algorithm_run.py --tunnel west --tunnel-goal .15 3.2 0 --wheel-proportional-gain 1.0 --library artifacts/algorithm_framework_20261130/native_matrix/libds_algorithm_sim_native.so --output <新目录>`。反向起始位姿及参数记录在 `west_tunnel_candidate.json` 和当前反向运行 `run.json`。完整正反向证据和负例仍需齐全。
- H08 两类用例在已有地图库均有安全等待与恢复失败。隔离 ROGMap 候选待授权构建，范围在 `artifacts/algorithm_framework_20261201/rog_decay_candidate`。确认候选宿主实际链接候选库后，复验同场景并收齐 5 次横穿、5 次堵路释放。旧地图和工作区入口按当前基线保留。
- H11 仍有 Nav2 接口和构建依赖。H03 旧插件完整回归、H09 实测故障重复、动态回放和 A–E 正式整套验收仍待补证。2 倍速两轮失败保留供性能诊断。

## 额度到 5% 时的交接

矩阵停止启动后续试验，C 组第三轮按中断归档。本批 B 30/30，A 18/30，C 两轮 20/30，D、E 闭环尚未开始。恢复时将 C 第三轮补测放在新目录，使用原清单核对同一版本，并在旧批次保留中断记录。D、E 继续串行矩阵。C 第三轮录包正常关闭，仿真退出，无升级和本批残留进程。[本批总表](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_01/summary.json) · [最后关停](../../../artifacts/algorithm_framework_20261202/ordinary_matrix_bag_01/c_03/shutdown.json)

</details>

<a id="20261202_algorithm_framework_handoff"></a>
<details>
<summary>20261202_algorithm_framework_handoff.md</summary>

# 独立导航仿真交接

总体 `NEEDS_FIX`。本轮工作在 `simulation` 工作区。验收口径为现行 v1.1，台阶已从矩阵移除。[详细改造记录](20261201_algorithm_cad_and_tunnel.md) · [验收口径](../../../architecture/algorithm_plugins/03_HUMAN_ACCEPTANCE.md)

## 已取得证据

- B 组西隧道完成一次从西向东的完整任务。接近、入口对齐、穿越、退出、重定位、导航恢复和到点全通过。34,517 个 CAD 采样中最小侧隙 8.19 mm，最小顶隙 4.58 mm。终点误差 12.4 mm、0.93°，真实停止、接触和关停通过。本次运行记录在开启 75 mm 搜索余量和终点纠偏前。[完整评分](../../../artifacts/algorithm_framework_20261201/b_west_p100_01/assessment.json)
- 0.7° 停令纠偏版本，B 组固定路线前两轮通过。第三轮第二项在轨迹到期前已进入航向容差并开始停车，余下确认时间不足，最终汇总 21/30，H05 `NEEDS_FIX`。[三轮聚合](../../../artifacts/algorithm_framework_20261201/b_h05_heading_inner_failed_round_03.json)
- 最新执行器允许在轨迹有效期内已开始停车的情况下，于到期后最多 1 仿真秒完成静止观察，只发布零指令。过期后禁止执行转向、平移动作或旧轨续行。到点误差与持续静止门槛沿用原值。该版本的首轮验证目录为 `b_ordinary_stop_verify_01`。
- 静态 A–E 规划进程固定 10 路线结果 50/50，契约和原生适配检查 10/10。仿真规划超时注入验证旧轨续行约 170 ms 后撤销，真实停车通过。时钟暂停时撤销任务，恢复后验证实际停止。两个用例均有关闭后的 ROS bag。[规划前检查](../../../artifacts/algorithm_framework_20261201/cad_route_worker_preflight_v2.json) · [规划超时](../../../artifacts/algorithm_framework_20261201/b_replan_timeout_bag_03/assessment.json) · [时钟暂停](../../../artifacts/algorithm_framework_20261201/b_clock_pause_01/assessment.json)
- 横穿和堵路释放均观测到物理等待、零接触与安全关停，障碍移除后因历史占据滞留超时。B 组横穿、堵路释放仍待通过。[横穿](../../../artifacts/algorithm_framework_20261201/b_live_crossing_02/assessment.json) · [堵路释放](../../../artifacts/algorithm_framework_20261201/b_live_block_release_current_01/assessment.json) · [占据复算](../../../artifacts/algorithm_framework_20261201/b_live_crossing_01/offline_occupancy_diagnosis.json)

## 恢复工作所需信息

1. 先核对 `artifacts/algorithm_framework_20261201/b_ordinary_stop_verify_01`，继续使用 `scripts/sim_algorithm_run.py --cases config/algorithm_framework/profiles/ordinary_navigation_cad_candidate.json` 运行三轮完整同哈希测试。使用 `scripts/sim_algorithm_ordinary_matrix.py` 汇总场景、`b_static_sim.yaml` 和三次独立工作目录。超时、失败和中断证据保留。
2. ROGMap `ProbMap::applyDecay` 在占据格降入未知时失去跟踪，可能无法完成配置的衰减。隔离副本与变更位于 `artifacts/algorithm_framework_20261201/rog_decay_candidate`。收到明确许可后，只在该目录构建 `source/rog_map`，以该隔离安装中的 `rog_map_DIR` 重新链接 `ds_algorithm_sim_map_host`。先核对 `link.txt` 确认使用候选静态库，再以同一横穿与堵路夹具、原感知与 CAD 单边界复验。原 `build/`、`install/` 与车辆入口继续作为基线。[候选差异](../../../artifacts/algorithm_framework_20261201/rog_decay_candidate/decay_candidate.diff)
3. 西隧道反向应复用独立运行器，参数为 `--tunnel west --tunnel-goal -4.8 3.5 0 --spawn-pose -0.3 3.5 .08 0 --initial-imu-pose -0.2442402809948698 3.336405309507516 0.278643863403111 0 0 0 --wheel-proportional-gain 1.0`。沿用 `--library artifacts/algorithm_framework_20261130/native_matrix/libds_algorithm_sim_native.so`、默认请求 RTF 0.4 和全新 `--output`。单段开发用例确认后收齐正式双向各五次及负例。
4. 剩余 A、C、D、E 普通导航，A–E 动态和隧道正式重复，定位退出、取消、时钟回退与重置，全量回放及 Nav2 构建依赖独立性仍需现行版本证据。32 层建图、地图保存重载及 2.0 倍速也仍需专项复验。

本轮用现有隔离原生库进行仿真，AGENTS.md 要求 ROGMap 候选构建另行明确授权。最终状态以证据摘要和各运行目录的 `assessment.json` 为准。

## 额度到 5% 时的现场状态

最新停车确认版本首轮十路线 10/10，前向、绕角、航向、最终真实停车和接触均通过。聚合还差两轮。运行器正常退出，无关停升级和本次进程残留。ROGMap 候选未收到新增构建授权。
[最新评分](../../../artifacts/algorithm_framework_20261201/b_ordinary_stop_verify_01/assessment.json) · [关停记录](../../../artifacts/algorithm_framework_20261201/b_ordinary_stop_verify_01/run.json)

</details>

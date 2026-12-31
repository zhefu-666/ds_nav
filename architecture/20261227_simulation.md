# simulation 架构与版本索引 · 2026-12-27

## RMUL 比赛模拟与强化学习

![功能架构](20261227_architecture_rl.svg)

在仓库根目录运行下列命令。旧脚本继续接受原参数，开发时直接导入模块。

| 功能 | 兼容入口 | 实现 |
|---|---|---|
| 3v3 比赛、回放 | scripts/sim_rmul_3v3.py | [rmul.arena](../rmul/arena.py) 与 [回放模板](../rmul/rmul_replay.html) |
| 1v1 与 Gazebo | scripts/sim_rm_arena_duel.py | [rmul.duel_gazebo](../rmul/duel_gazebo.py) |
| 训练 | scripts/rmul_ppo.py | [learning.ppo](../learning/ppo.py) |
| 1v1 环境 | scripts/rmul_rl_env.py | [learning.duel_env](../learning/duel_env.py) |
| 3v3 环境与评估 | scripts/rmul_team_env.py | [learning.team_env](../learning/team_env.py) |
| 人工接管 | scripts/sim_hitl_teleop_recorder.py | [learning.hitl](../learning/hitl.py) |

[裁判核心](../rmul/referee.py) 与 [2027 规则](../rmul/rules_2027.py) 可在无 ROS 的 Python 进程中运行。1v1 复用仓库的 Grid 和先验地图，3v3 读取仿真场地资源。运行时保留整个仓库的相对路径。ROS 仿真桥将裁判核心与自身一起安装，旧安装目录需要更新后才能使用新版桥接。实车启动入口不变。

对战加载 [1v1 决策接口](../learning/decision_interface.py) 和 [3v3 团队策略](../rmul/team_policy.py)。无界面环境依赖 NumPy、SciPy、Pillow 和 PyYAML。训练额外使用 PyTorch，ONNX 只在选用相关策略时加载。场景配置仍在 [config/algorithm_framework/simulation](../config/algorithm_framework/simulation/)。

```bash
python3 -B scripts/sim_rmul_3v3.py --help
python3 -B -m learning.ppo --help
python3 -B -m learning.team_env --help
python3 -B -m pytest -q tests/test_package_layout.py
```

新测试与已有测试均纳入版本管理。训练权重、临时回放与运行日志放到 artifacts/。下方列表保留拆分前的文件状态，仅用于追溯。

## 整理前的版本基线

基线为 `00b16de0029138bb359fa47daca7096b34ed976f`。核对时本地 HEAD、origin/simulation 缓存和服务器 simulation 分支一致。下表仅覆盖整理前的 36 个工作区文件，M 为已修改，U 为尚未跟踪。分组用于审查，组之间存在依赖。

## 入口与边界

- 实车从 [start.bash](../start.bash) 进入。当前本地脚本依次包含双雷达 Point-LIO、GICP、navigation2、bt_manager 与通信启动命令。裁剪过滤启动行已注释。远端实车部署未核实。
- 算法仿真从 [sim_algorithm_run.py](../scripts/sim_algorithm_run.py) 进入，执行层在 [ds_navigation_executor](../src/algorithm_framework/ds_navigation_executor/)。参见[插件规范](algorithm_plugins/01_ARCHITECTURE_SPEC.md)。与实车启动链分开核验。
- 对战入口为 sim_arena_duel.py、sim_rm_arena_duel.py 和 sim_rmul_3v3.py。后者组合赛场、赛制、裁判、控制和团队策略。轮腿模型及运行示例见[说明](../src/simulation_integration/wheel_legged_description/README.md)。
- src/simulation 为独立子模块，锁定 be40e3dbf0c493db17e5d6f019697c2399546fa0，本机目录为空。主仓源码快照不含其内容、外部依赖和构建产物。

## Git 分支取舍

|提交|核对结果|
|---|---|
|00b16de0|当前基线，已有轮腿与 1v1 对战|
|64077cb5|已在基线历史中，包含算法框架依赖调整|
|1b32a95c|auto-iter 和 143522 实验分支共享。当前 CMake 已无 nav2_util 和 nav2_costmap_2d 引用。旧版仍依赖 rog_map，保留当前兼容层|
|954f3653|105500 实验分支仅增加 YAML 头注释，未引入|
|0321c9c4|085052 实验分支仅增加隔离验收文件，未引入|

## 迁移前的工作区文件（历史快照）

### 仿真运行与隔离域

覆盖 218–221 的启动与试验脚本，执行器仍要求本机回环。另有停止超时与恢复时间戳调整。

- M [scripts/sim_algorithm_dynamic_matrix.py](../scripts/sim_algorithm_dynamic_matrix.py)
- M [scripts/sim_algorithm_ordinary_run.py](../scripts/sim_algorithm_ordinary_run.py)
- M [scripts/sim_algorithm_run.py](../scripts/sim_algorithm_run.py)
- M [scripts/sim_algorithm_trial.py](../scripts/sim_algorithm_trial.py)
- M [scripts/sim_algorithm_tunnel_matrix.py](../scripts/sim_algorithm_tunnel_matrix.py)
- M [scripts/sim_nav_trial.py](../scripts/sim_nav_trial.py)
- M [scripts/sim_tunnel_mission.py](../scripts/sim_tunnel_mission.py)
- M [src/algorithm_framework/ds_navigation_executor/executor.py](../src/algorithm_framework/ds_navigation_executor/executor.py)

### 规划参考点

plugins.py 对特定边界目标尝试偏移 0.025 m 的参考点。单独核验目标误差和可达性。

- M [src/algorithm_framework/ds_navigation_executor/plugins.py](../src/algorithm_framework/ds_navigation_executor/plugins.py)

### 轮腿桥接与限幅

命令门和轮腿适配器都接受运动限制，关联测试需同步保留。

- M [src/simulation_integration/huananhu_sim_bridge/scripts/sim_command_gate.py](../src/simulation_integration/huananhu_sim_bridge/scripts/sim_command_gate.py)
- M [src/simulation_integration/huananhu_sim_bridge/scripts/sim_wheel_legged_adapter.py](../src/simulation_integration/huananhu_sim_bridge/scripts/sim_wheel_legged_adapter.py)
- M [src/simulation_integration/huananhu_sim_bridge/tests/test_command_gate.py](../src/simulation_integration/huananhu_sim_bridge/tests/test_command_gate.py)

### 对战、战术与人工接管

两个旧对战入口已经导入 rmul_tactics，后者依赖 rl_decision_interface。缺少新增文件会造成导入失败。

- M [scripts/sim_arena_duel.py](../scripts/sim_arena_duel.py)
- M [scripts/sim_rm_arena_duel.py](../scripts/sim_rm_arena_duel.py)
- U [scripts/rmul_rl_env.py](../scripts/rmul_rl_env.py)
- U [scripts/rmul_tactics.py](../scripts/rmul_tactics.py)
- U [scripts/sim_hitl_teleop_recorder.py](../scripts/sim_hitl_teleop_recorder.py)
- U [scripts/test_rl_decision_hitl.py](../scripts/test_rl_decision_hitl.py)
- U [src/algorithm_framework/ds_navigation_executor/rl_decision_interface.py](../src/algorithm_framework/ds_navigation_executor/rl_decision_interface.py)

### RMUL 3v3、策略训练与回放

保留三份场景配置、回放页面及测试。根目录忽略规则包含跨组测试例外，应与测试一起保存。

- M [.gitignore](../.gitignore)
- M [src/simulation_integration/wheel_legged_description/README.md](../src/simulation_integration/wheel_legged_description/README.md)
- U [config/algorithm_framework/simulation/rmul_realism.yaml](../config/algorithm_framework/simulation/rmul_realism.yaml)
- U [config/algorithm_framework/simulation/rmul_referee_example.json](../config/algorithm_framework/simulation/rmul_referee_example.json)
- U [config/algorithm_framework/simulation/rmul_takeover.json](../config/algorithm_framework/simulation/rmul_takeover.json)
- U [scripts/rmul_2027.py](../scripts/rmul_2027.py)
- U [scripts/rmul_conditions.py](../scripts/rmul_conditions.py)
- U [scripts/rmul_control.py](../scripts/rmul_control.py)
- U [scripts/rmul_field.py](../scripts/rmul_field.py)
- U [scripts/rmul_match.py](../scripts/rmul_match.py)
- U [scripts/rmul_ppo.py](../scripts/rmul_ppo.py)
- U [scripts/rmul_replay.html](../rmul/rmul_replay.html)
- U [scripts/rmul_team_env.py](../scripts/rmul_team_env.py)
- U [scripts/sim_rmul_3v3.py](../scripts/sim_rmul_3v3.py)
- U [scripts/sim_rmul_gazebo.py](../scripts/sim_rmul_gazebo.py)
- U [scripts/test_rmul_2027.py](../scripts/test_rmul_2027.py)
- U [scripts/test_rmul_ppo.py](../scripts/test_rmul_ppo.py)

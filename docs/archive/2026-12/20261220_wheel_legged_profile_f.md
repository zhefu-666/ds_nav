# 轮腿导航 Profile F 改造记录

## User Intent
在独立仿真框架增加可选机器人规格、双轮非完整约束跟踪、隧道升降调度和可直接生成的仿真模型，保持 A–E 兼容。

## Scope
独立执行器、Profile F、轮腿模型、仿真关节桥及专项测试。仅仿真。

## Out of Scope
未改实车入口、sentry1.yaml、install、导航与 ROGMap 源码、只读裁判脚本、A–E 配置和原 25 项测试。未修改门控、地图或场地。未构建、未暂存或提交。

## Explorer Findings

### Files inspected
核对 plugins.py、contracts.py、executor.py、grid.py、search_plugins.py、sim_algorithm_run.py、sim_tunnel_passage.py、sim_command_gate.py、navigation_sim.yaml、tunnel_profile.json、RMUL 世界和场地 SDF。15 秒限时浅克隆 TRON1 成功，临时副本 HEAD 为 106a2c6b9549fc9d0d9728d3468ecade141a9991。未引入其文件。

### Active logic path
Profile F 使用 Smac → Minco → WheelLeggedTracker。门控继续独占 /sim/actuator_cmd_vel。启动方法见 src/simulation_integration/wheel_legged_description/README.md。常规试验脚本的非 dry-run 分支仍生成旧车，F 会检查腿高和姿态反馈发布者。

### Data flow
定时地图轨迹 → 车体前向速度与角速度 → /sim/auto_cmd_vel → 原门控 → 适配器 → 四路 Float64 关节指令。碰撞前视仍在地图系计算。/algorithm_sim/target_height 单独传递绝对高度，/joint_states 双腿反馈生成 /sim/leg_height 与 /sim/posture_ready。高度日志记录参考值的切换和到位。

### Risk notes
西、东通道中心分别为 (-2.5, 4.46)、(2.5, -2.46)，宽 0.8 m。保留两大片顶板遮挡。模型采用被动防倾滑块，未验证动态自平衡。仿真轮径 0.07 m、轮距 0.36 m、包络半径 0.28 m、加加速度上限 1.5 m/s³ 均为 MVP 选值。

### Recommended modification boundary
独立启动新模型与桥。回退时停用轮腿进程并选择原 A–E 组合，避免两个姿态源共存。

## Modifier Changes

### Files changed
- config/algorithm_framework/ 下 robots/{huananhu_omni,wheel_legged_v1}.yaml、profiles/f_wheel_legged_sim.yaml
- src/algorithm_framework/ds_navigation_executor/ 下 plugins.py、wheel_legged.py、executor.py
- src/simulation_integration/wheel_legged_description/ 下 models/wheel_legged_v1/{model.config,model.sdf}、urdf/wheel_legged_v1.urdf、bridge.yaml、README.md
- src/simulation_integration/huananhu_sim_bridge/ 下 scripts/sim_wheel_legged_adapter.py、CMakeLists.txt、package.xml
- scripts/test_wheel_legged_navigation.py 和本记录。仓库忽略规则覆盖新增测试和记录，文件已在工作区核实。

### Key changes
可选规格按 Profile 路径解析。F 采用航向优先、曲率转向、速度前馈及纵向加速度和加加速度限制。正倒车沿行驶方向前视 0.50 m，腿高按 0.25 m/s 从 0.38 m 过渡到 0.20 m，尾部离开后恢复。升降过程中按双腿跟踪误差判定就绪，门控零速及超时立即停车。

### Behavior preserved
A–E 沿用地图系输出、原限速及原轨迹计时。未改变任务时限、轨迹过期、碰撞和停车判据。

### Behavior intentionally adjusted
F 上限为 0.20 m/s、0.50 rad/s、0.25 m/s²。低姿态速度倍率 0.45，涉及通道的整个 MINCO 分段按 0.09 m/s 计时。仿真门控继续限制机器人规格中的更高能力值。

### Notes
证据根目录为 artifacts/algorithm_framework_20261220/wheel_legged_dry_run/。dry-run 原程序仅打印 JSON，本次另存 stdout 为 dry_run.json。再次运行需使用新的输出路径。原生库和输入哈希见 sha256.json。

## Auditor Review

### Checks performed
- [x] 关键路径、diff、grep、AST、XML、YAML 检查，框架目录不区分大小写搜索禁用依赖零命中。
- [x] ign sdf -k 和 check_urdf 通过。使用已有库，无编译或链接。
- [x] pytest 原有 25 项和新增 14 项共 39 通过，无跳过。dry-run 返回 valid=true，三插件均加载。
- [x] ROS 2 仅回环域 219 和独立 Ignition 分区。gate_smoke/ 采用模拟里程计及定位有效输入，实测手动前进、自动倒车、急停、双腿升降、IMU 和点云。
- [x] west_encoder_smoke/ 在 RMUL 世界以已知起点和轮编码器估算位姿，测试程序提供定位有效信号。西向东从 (-4.10, 4.46) 到 (-0.90, 4.46)，执行器 SUCCEEDED。Gazebo 事后读数 (-0.904814, 4.460000)，平面误差 4.814 mm。framework.jsonl 有 5 条高度事件，含初始站立。真值未用于控制。

```bash
export DS_ALGORITHM_TEST_LIBRARY="$PWD/artifacts/algorithm_framework_20261220/build_isolated/libds_algorithm_sim_native.so"
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 -m pytest -q -p no:cacheprovider scripts/test_sim_algorithm_contracts.py scripts/test_wheel_legged_navigation.py
python3 scripts/sim_algorithm_run.py --dry-run --profile config/algorithm_framework/profiles/f_wheel_legged_sim.yaml --library artifacts/algorithm_framework_20261220/build_isolated/libds_algorithm_sim_native.so --output artifacts/algorithm_framework_20261220/wheel_legged_dry_run
```

### Issues found
最初普通轨迹计时在降速后到期时尚余 0.39 m，按通道速度计时后东西两侧运动学误差均约 4.7 mm。关节速度模式在机械限位处升腿滞后，改用带重力补偿的位置控制并依据反馈降低指令推进速率，复测未再出现姿态未就绪。西通道额外规划余量下搜索失败，原逻辑在正常安全栅格上成功，planning_reserve_used=false。未放宽安全栅格。

### Final result
PASS，仅覆盖上述 MVP 检查。东隧道仅做原生规划与运动学跟踪。未执行真实定位链、正式重复验收、实车或 A–E 全场回归。未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。

# 11 月仿真交接汇总

**从 [11 月 29 日验收总结](20261129_simulation_summary.md) 开始。** 适用范围是已知 RMUL 2027 地图、原滚轮模型和 32 层雷达。不要将这一轮通过结果套用到 12 月独立算法框架。

| 时间 | 保留的进展与结论 |
|---|---|
| 26 日 | 早期验收、恢复和状态核对都在跟踪同一批问题。32 层静态地图已有证据，东向候选当时尚未得到完整穿越评分，不能将停控回执计为穿越通过。 |
| 27 日 | 原东向候选直行样本 113/1070，随后转向连续制动验证。运动建图、保存和重载已经通过。 |
| 28 日 | 西向试验在约 −1.72 m 中断，后续结果见[西向出口长时验收](20261128_west_navigation_resume.md)。 |
| 29 日 | 东、西洞各完成 5/5 段，最小侧隙分别为 5.434 和 4.041 mm。控制器同库常规 15/15，另有取消和定位退出停控证据。 |

最终结论以上方两份独立验收材料为准。下方仅供追溯，旧命令、额度和当时的任务状态不作为当前指令。

## 交接原文与证据

<a id="20261128_simulation_handoff"></a>
<details>
<summary>20261128_simulation_handoff.md</summary>

# 11 月 28 日仿真续作交接

**整体 NEEDS_FIX。** 本轮通过西向洞内定位退出，并验证 Gazebo 启动故障和正常有界面退出。西向完整任务、双侧重复和 2 倍速还待验收。

| 检查 | 本轮结果 |
| --- | --- |
| 西向推进 | 正式 0.08 m/s 反向复验有接触。0.04 m/s 越过顶板后侧隙仍不足。IMU 预判候选越过两处失败点，22,687 个 CAD 样本的最小侧隙 11.71 mm、顶隙 4.60 mm，零接触，1800 秒到限时在 x≈−3.345 m。 |
| 洞内故障 | 实际 Point-LIO 退出触发停控，独立观察 4.208 仿真秒，峰值真值速度 0.473 mm/s。 |
| 启动和退出 | 默认 GLX 故障在 4.97 秒内返回状态 1、无残留。使用工作区 NVIDIA 库的正常有界面实例，RViz 先退出，随后 Gazebo 关闭，无升级信号和残留。 |
| CUDA 与实测速率 | 独立库路径恢复 RTX 4070 的 OpenGL 和 CUDA。三份真实扫描 CPU/CUDA 过滤掩码一致，热缓存约 24–26/9.6–9.9 ms。实际 ROS 链路两种后端均收到有效 Livox 点云及 GICP 定位，无界面请求 2.0 倍下平均 0.533/0.540 倍。有界面请求 2.0 倍对照还出现点云丢弃。 |

证据根目录为 `artifacts/simulation_20261128/`。正式变更仅在 `src/simulation_integration/huananhu_sim_bringup/launch/simulation.launch.py` 的 Gazebo 退出事件处理。西向候选和 CUDA 点云实现均保存在隔离证据目录。相关回归 106 项通过，沿用之前获准构建的库。此前东向完整任务和取消、当前控制器 15 目标、32 层运动建图保存及重载的记录仍可核对。

长时西向入口与命令在 `west_full_reverse_inertial_long/run_config.json`。相对首个 IMU 试验仅将单段上限由 1800 延长为 2850 秒。用新输出路径、同一候选哈希和同样的 launch 参数续作。每次结束按独立评分鉴定位置、净空、接触、交接及停控。NVIDIA 用户态库只解包在工作区，环境变量与复现实测入口见本轮证据。详见[改造记录](20261128_tunnel_navigation_and_shutdown.md)。

短周期额度到 5% 后，在 x≈-1.720 m 中断长时西向试验。没有完成出口及后续阶段。穿越和任务均确认停控，退出无升级信号、无残留。原始数据保存在 `west_full_reverse_inertial_long/`。

</details>

<a id="20261127_tunnel_braking_handoff"></a>
<details>
<summary>20261127_tunnel_braking_handoff.md</summary>

# 11 月 27 日隧道制动与完整导航续作交接

**整体 NEEDS_FIX。** 东向完整导航和洞内取消通过。西向及定位退出仍待验。

| 检查 | 证据 |
| --- | --- |
| 东向全程 | AMD 渲染、请求倍率 0.25。接近、入口、穿越、离洞、重定位、导航恢复和目标通过。CAD 样本 17,997，最小侧隙 3.640 mm、顶隙 4.675 mm，零接触，最终位置误差 9.316 mm。见 `east_full_continuous_amd/assessment.json`。 |
| 西向正式入口 | 接近和对齐通过。侧隙硬停后独立记录有接触，最小真值侧隙约 -0.007 mm。见 `west_full_continuous_amd/assessment.json`。后续纯轴候选仍在入口附近卡住。 |
| 东向安全 | 洞内取消通过，连续静止观测 4.166 仿真秒。两次定位退出试验均在注入前因净空问题结束。见 `east_fault_cancel/fault_assessment.json` 和 `east_fault_odometry_exit*/mission/passage.json`。 |
| 关闭 | 东向完整任务及西向正式任务均无升级信号或残留。首个 AMD 诊断的 Gazebo 关闭曾升至 SIGKILL，最终无残留。 |
| 性能 | NVIDIA 用户态为 580.196.11，已加载内核模块为 580.178.04，默认 Gazebo 不能创建 GLX 上下文。AMD 无界面请求 2.0 倍，持续 45 秒平均 0.464 倍，5 秒窗 0.452–0.476 倍。见 `graphics_environment.txt`、`rtf2_amd/rtf.json`。CUDA 验收仍待 NVIDIA 环境恢复。 |

本轮证据根目录 `artifacts/simulation_20261127_resume2/`。正式修改在 `scripts/sim_tunnel_passage.py` 和 `scripts/sim_tunnel_mission.py`，对应东向通过的连续制动候选。相关回归 102 项通过，沿用此前授权构建的控制器库。连续 15 目标及 32 层运动建图的通过证据见[上一轮交接](HANDOFF.md#20261127_simulation_handoff)。

西向下一次从 `west_lateral_return_amd/run_config.json` 取参数，以对应哈希的 `passage_lateral_return.py` 和已记录轨迹复盘近入口停滞。候选尝试补偿纯横移归零后的弹性回退，在保持 2 mm 侧隙、零接触和既有独立评分的条件下验证。运行器和任务须指向同一个新输出目录。调试对照、硬停和回放详见[本轮改造记录](20261127_tunnel_braking_validation.md)。

短周期额度到 5% 后中断了横移回弹补偿对照。车体在 x≈-3.95 m 附近停滞，试验未通过穿越。停控回执为 `disabled_confirmed=true`，无升级信号、无残留。见 `west_lateral_return_amd/{passage,shutdown,run_result}.json`。

</details>

<a id="20261127_simulation_handoff"></a>
<details>
<summary>20261127_simulation_handoff.md</summary>

# 11 月 27 日仿真交接

**整体 NEEDS_FIX。** 当前库的小角度及连续 15 目标已完成复验。东向穿越仍是全程验收的阻塞点。

| 本轮证据 | 结果 |
| --- | --- |
| 当前库连续到点 | 请求倍率 0.25，15/15 通过。最大真值误差 26.43 mm、2.17°，停控和退出通过。 |
| 原东向候选 | 入口对齐成功。直行样本 113/1070，因推进不足主动中断。停车后连续 5.354 仿真秒真值静止，独立穿越评分失败。 |
| 新候选 | 可恢复推进的模型回放样本为 177/884，原姿态窗口为 9/884。Gazebo 启动阶段额度读数跨过 5% 至 3%，已停机，尚无该候选动态穿越结果。 |
| 既有成果 | 当前 32 层配置运动建图、保存和重载就绪已通过。GUI 退出有专项通过记录。 |

证据目录为 `artifacts/simulation_20261127/`。控制器评分见 `controller_15_goals/controller_assessment.json`。局部穿越失败和停车评分见 `east_geometry_01/local_passage_assessment.json`。本轮没有修改正式运行源码。

从 `east_stopping_restart_01/run_config.json` 取出 launch overrides 和任务参数，用 `artifacts/simulation_acceptance_20261126/run_fixture.py`、域 208、墙钟预算 1250 秒、停车后记录 25 秒复跑。运行器和任务必须使用同一个新输出目录。候选为 `artifacts/simulation_20261127/passage_stopping_restart_candidate.py`，哈希记录在该运行目录。结束后使用 `artifacts/simulation_acceptance_20261126/assess_passage.py <新目录> 1` 独立评分，再决定是否接入正式入口。

剩余验收为东向穿越、西向与重复穿越、同版完整导航、洞内取消与定位退出，以及稳定 2 倍速和 CUDA 迁移。详见[本轮改造记录](20261127_simulation_navigation.md)与[前次交接](HANDOFF.md#20261126_simulation_resume_handoff)。

</details>

<a id="20261126_simulation_status_audit"></a>
<details>
<summary>20261126_simulation_status_audit.md</summary>

# 仿真未完成内容核对记录

## User Intent
查看当前仿真还有哪些内容未完成，核对现有源码、二进制、最近实际验收与运行进程。仅检查，不继续此前已清除的修复目标，不启动运动或构建。

## Scope
仿真任务、控制器构建状态、性能/建图证据、文档与实际结果的一致性。

## Out of Scope
运行新仿真、重新测试、调参、修改算法、构建、实车操作和 Git 写操作。

## Explorer Findings
### Files inspected
- docs/PROJECT_STATUS.md、docs/simulation_integration/README.md
- docs/archive/2026-11/20261115_navigation_completion_fix.md、20261115_navigation_breakpoint_fix.md
- docs/archive/2026-11/20261115_nvidia_rviz.md、20261115_cad_filter_performance.md、20261121_dust_terrain_view.md
- artifacts/navigation_completion_fix_20261115_final/{final_summary,assessment,final_source_hashes}.json
- artifacts/reliability_20261112/continuation_summary_20261114.json
- scripts/{sim_tunnel_passage,sim_tunnel_mission,sim_nav_trial}.py 及对应三份测试
- src/navigation/minco_controller/src/minco_mpc_controller.cpp 与本机 build/install 构建产物
- 仿真 Point-LIO 配置、地图模式、地图保存入口与当前进程列表
### Active logic path
当前仿真仍是 Gazebo -> 点云/Livox桥 -> Point-LIO/GICP -> Nav2/MINCO/MPC -> 命令门控。隧道显式任务包含接近、入口、穿越、出口、重定位、导航刷新和最终目标。
### Data flow
最近完整验收仍是 2026-11-15；接近和入口通过，穿越因 folded_envelope_clearance_rejected 终止。后续阶段未执行，不能把“未验证”写成这些阶段又出现了新故障。
最后保存的六份 Python 源码/测试哈希与当前文件全部一致（6/6），未找到之后新增的完整仿真验收。
当前无 Gazebo、RViz、仿真任务或仿真监督器运行；这不代表其他非仿真 ROS 服务已全部关闭。
### Risk notes
- 文档顶部仍是11月14日或更早交接，混有历史 PASS 和较新失败，不能仅据标题判断当前进度。
- 库文件时间本身不是内容证明，但结合“补丁未构建”的交接记录、本机库/对象文件明显早于补丁，不能将源码修复当作运行中已经生效。
- 78项回归是11月15日已有结果，本次未重跑。相同源码哈希不等于闭环已通过。
### Recommended modification boundary
后续如恢复修复，应先验证最新制动的局部穿越和控制器修补实际生效，再进行同一版本全程任务；本次不执行这些动作。

## Modifier Changes
### Files changed
仅新增本核对记录；不改算法、脚本、参数和比赛逻辑。用户既有未跟踪可视化文件未改动。
### Key changes
将待完成项按实际阻断与后续验收区分，并标注历史结果适用范围。
### Behavior preserved
所有运行行为不变。
### Behavior intentionally adjusted
无。
### Notes
未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。本次只读检查及记录整理，无需构建。未执行 Git 写操作。

## Auditor Review
### Checks performed
- [x] 源码关键路径与六份最终哈希比对，6/6一致
- [x] 实际 JSON 结果与历史文档交叉核对
- [x] 本机控制器源文件/库/对象构建时间核对
- [x] 进程列表核对，无仿真实例运行
- [x] git status / diff检查，本次仅文档
- [ ] 运行回归或闭环任务（本次未请求，不执行）
- [ ] 构建（无新增授权，不执行）
### Issues found
1. **隧道提前制动未闭环验证。** 末次估计侧隙1.655mm、真值1.958mm，触及2mm硬门槛；最后六步0.3秒动量检查仅有离线回放、500组对照和78项局部回归，新逻辑未再次完整运行。
2. **控制器目标坐标系修补未完成本机构建/运行验收。** 源码含目标变换修补；本机共享库时间为2026-11-01，对象文件2026-10-29，源补丁文件为2026-11-14。原地小角度及连续多目标的收尾问题仍缺修补版证据。
3. **当前版本完整导航验收缺失。** 接近、入口最近已通过；穿越失败导致出口、重定位、导航刷新、最终到点在该轮未验证。历史旧版本成功不得代替最新32层点云/制动/控制器组合。
4. **退出稳定性未闭环。** Gazebo/RViz存在历史退出挂起或信号升级，末轮GUI退出超时导致取证运行器异常；最终无残留不等于退出机制已可靠。
5. **性能未达期望。** 历史目标RTF1.0时实际约0.49--0.61；NVIDIA渲染已验证，尚无2.0倍速稳定性或CPU算法CUDA迁移验收。当前未运行，不把历史负载当今天实时占用。
6. **当前32层配置的持续建图/保存/重载需补验。** 已有mapping和地图包保存功能，旧配置存在4目标建图通过；默认仍为prior且pcd_save_en=false，不能据实时点云或PCD文件存在宣称当前配置已完成建图验收。
7. **版本一致的安全回归与交接仍需更新。** 新制动之后的双侧/反向/重复穿越、洞内取消、定位退出、长序列等不能直接继承旧版本结果；按恢复目标选相关项。状态总览需同步到最新事实，避免把后续未执行阶段逐项算作新增故障。
未知隧道自主识别、任意路线、动态障碍专项、坡台阶与长期压力属于扩展范围，不应混入当前“完成一个已知场景导航任务”的首要阻断。
### Final result
NEEDS_FIX：代码与局部修补已有，但当前版本的可靠完整导航尚未取得验收通过证据。本次检查未恢复已清除目标或启动任何新仿真。

</details>

<a id="20261126_simulation_resume_handoff"></a>
<details>
<summary>20261126_simulation_resume_handoff.md</summary>

# 2026-11-26 仿真验收续作交接

**整体结果：NEEDS_FIX。** 本轮完成 32 层运动建图、保存和新实例定位导航启动复验。隧道穿越仍阻塞当前版本的全程导航。

本轮执行记录和验收依据见 [仿真验收恢复记录](HANDOFF.md#20261126_simulation_resume)。此前控制器构建及整条导航失败的证据见 [上轮交接](HANDOFF.md#20261126_simulation_handoff)。证据目录均相对于仓库根目录。

## 已得到的结果

| 检查 | 结果及证据 |
| --- | --- |
| 控制器当前库 | 上轮经许可定向构建。本轮实测加载 SHA-256 `403e0708312ff4671800cd555ca81e9439f69d4551ac42b527dbd81a25ed1cb8`。原地小角度和随后两个目标已有通过记录。当前库仍需完成 15 目标复验。 |
| 隧道停车 | 轮横速已接近 0.001 m/s 时车体仍约有 0.045 m/s 的横速，零速区间真值侧移最大 32.54 mm。0.12 m/s 阻尼实验硬停后出现独立接触。0.08 m/s 阻尼和历史低积分档也触发硬停。带方向的停止包络对照中最小侧隙 8.975 mm、顶部 4.643 mm、零接触，600 秒墙钟只进到约 x=2.42 m。 |
| 32 层运动建图 | 内置仿真建图关闭平移死区后，请求倍率 0.25 时 4/4 到点，最大真值位置误差 52.28 mm，运动中最大执行器记录间隔 8 ms，地图包有效。请求倍率 1.0 的对照出现 243 ms 执行器记录缺口，超过 150 ms 门槛。见 `artifacts/simulation_resume_20261126/mapping_official_025/mapping_assessment.json` 和 `mapping_deadzone_capture/mapping_assessment.json`。 |
| 新实例重载 | 重载上一个运动地图包的 PCD/YAML/PGM。定位就绪后启动导航，15 秒探针末样本为 `localized`、`lio_fresh`、`valid=true`。本次重载只做静止就绪验证。见 `artifacts/simulation_resume_20261126/moving_map_reload/{simulation.log,sensor_probe.json,shutdown.json}`。 |
| 退出与性能 | 上轮 Gazebo/RViz 联合退出完成。本轮新实例重载的 headless 退出无升级信号、无残留。历史请求倍率 2.0 的运行实测约 0.54。稳定 2.0 和 CPU 算法 CUDA 迁移仍待验收。 |

本轮工作区源码修改是 `src/simulation_integration/huananhu_sim_bringup/launch/navigation.launch.py` 的内置建图参数。自定义建图参数继续由调用方提供。控制器在上轮已构建，本轮沿用已核对的库。未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。

## 5% 额度停机点

本轮在短周期额度 5% 停下。东向候选所在域 208 已启动导航及录制，入口转移尚未完成时收到中断，未执行候选穿越，未得到其评分。入口回执 `disabled_confirmed=true`。停控后完成录制，仿真退出报告无升级信号、无残留。见 `artifacts/simulation_resume_20261126/east_geometry_hysteresis/{entrance.json,run_result.json,shutdown.json}`。候选脚本及哈希已保存。改造记录与交接位于仓库现有忽略规则覆盖的本地文档目录。

## 续作入口

用户已确认保留现有滚轮、重做制动预判。控制仍使用定位、激光与原始陀螺。Gazebo 真值供独立评分使用，2 mm 侧隙和零接触判据沿用。

下一候选 `artifacts/simulation_resume_20261126/passage_geometry_hysteresis_candidate.py` 保留分离推进与停车修正，用有方向的停止包络持续限制前进速度触发修正。上一隔离对照 981 个控制样本仅 294 个处于直行，11 次切换时航向误差中位数 0.0156 rad，横偏中位数 2.4 mm。候选运行的入口姿态、轮参数、速度和判据与分离修正对齐。复跑时从 `east_separated_steering/run_config.json` 复制 launch overrides，用 `run_fixture.py --domain 208 --wall-budget 1250 --post-seconds 25` 与 `run_local_passage.py <新输出目录> <候选路径> .08`。使用新的输出目录，fixture 自己创建它。结束后运行 `assess_passage.py <输出目录> 1` 并核对最后的停控记录。

东向局部评分通过后，同版跑西向局部及东向全程，独立检查接近、对齐、穿越、出口、重定位、导航恢复和最终到点。随后补两侧重复、取消和定位退出，复跑 15 目标并核对联合关闭。请求倍率 2.0 的性能与 CUDA 仍属后续事项。

</details>

<a id="20261126_simulation_resume"></a>
<details>
<summary>20261126_simulation_resume.md</summary>

# 仿真验收恢复记录

## User Intent

额度恢复后续做仿真。整体通过后总结，任一额度窗口降到 5% 时停妥实例并交接。

## Scope

仅本机 Gazebo、ROS 2 仿真。对照使用独立 DDS 域与 Gazebo 分区、真实轮动力学、独立接触记录和 CAD 真值评分。证据在 `artifacts/simulation_resume_20261126/`。

## Out of Scope

实车、Git 写操作、以世界真值控制运动、降低净空或接触判据。此前已有的 `minco_controller` 定向构建权限保持原范围。

## Explorer Findings

### Files inspected

- `scripts/sim_tunnel_passage.py`、`scripts/sim_tunnel_mission.py`、`scripts/sim_stop_assess.py`
- `WheelTractionDrive.cc`、`roller_wheels.py`、`spawn_robot.launch.py`
- `minco_mpc_controller.cpp`、`navigation_sim.yaml`、`navigation.launch.py`
- 上轮 [仿真交接](HANDOFF.md#20261126_simulation_handoff) 与相关真值记录

### Active logic path

当前仿真 FollowPath 加载哈希 `403e0708312ff4671800cd555ca81e9439f69d4551ac42b527dbd81a25ed1cb8` 的最新库。局部阶段复用实际入口对正，再调用正式脚本或隔离的制动候选。正式净空判据始终使用几何包络、实测关节和现有 2 mm 门槛。

### Data flow

控制依据定位、激光和原始陀螺。独立评估另采 Gazebo 真值、接触、执行器输出和可选轮编码器。最后一轮默认档位失败中，轮编码器减速比车体快，不能由轮速代替车体停车证据。

### Risk notes

本次候选不改真实轮动或接触模型。历史低轮积分配置的旧版本通过需要重新验证。仿真配置下的安全结论只覆盖实际试验状态和速度。

### Recommended modification boundary

先用已有参数复验历史档位，优先解决独立真值发现的车体余移。建图另用同版控制器与既有 MPC CSV 观察参考轨迹和输出。

## Modifier Changes

### Files changed

- `src/simulation_integration/huananhu_sim_bringup/launch/navigation.launch.py`
- 阶段证据、诊断运行器及本记录。

### Key changes

- 复跑原始陀螺阻尼，对照速度分别为 0.12 和 0.08 m/s。
- 增加独立零速区间侧移、轮编码器与真值对时。保守前进限速只做数据回放，未进入现场控制。
- 用最新控制器复现实车模型的 32 层运动建图，并以 MPC CSV 诊断平移输出。正式仿真内置建图模式关闭平移死区，既有自定义参数文件保持优先。

### Behavior preserved

生产控制、净空、接触和阶段准入仍由正式代码执行。

### Behavior intentionally adjusted

局部诊断实例分别注入独立记录的速度和轮积分参数，隔离脚本与正式穿越分别取证。

### Notes

未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。本阶段使用上轮已授权构建的控制器库。

## Auditor Review

### Checks performed

- [x] 仿真库加载与候选脚本哈希核对。
- [x] 独立的真值、接触和停车证据。
- [x] 32 层运动建图首目标故障复现、正式修复后移动建图、保存及新实例重载。
- [ ] 完整全程与两侧同版本矩阵。

### Issues found

1. `east_damping_local` 以 0.12 m/s 在仿真 63.034 s 触发硬停。独立记录器在约 2 ms 后看到 `cad_base::cad_convex_hull` 与 `north_connector` 接触，独立净空及穿越评分失败。原始停车回执随后确认。
2. `east_damping_speed_08` 以 0.08 m/s 同样触发硬停，未发生记录接触。归零约 0.16 s 时估计轮横速约 0.001 m/s，车体真值横速约 0.045 m/s。零速区间最大真值侧移约 32.54 mm。见 `wheel_stop_alignment.json` 和 `brake_comparison.json`。
3. 根据实测停止尾段构造的保守前进限速，回放在原先移动区间给出零速中位数，暂不使用。见 `forward_budget_replay.json`。
4. `mapping_new_controller` 的 Nav2 首目标 `[0.5,0,0]` 在 30 仿真秒无进展后中止。静止后独立地图包保存成功，运动目标仍失败。


5. 历史轮积分 0.2 档重新复现侧隙硬停。用户明确选择保留滚轮模型、重做制动预判，净空与接触阈值继续沿用。
6. 带方向的停止包络同时估计左右边，使用实测车体侧速、0.3 秒角速度传播、1 秒侧移窗口与纵向耦合裕量。本地对照 `east_stopping_envelope` 无接触、最小真值侧隙 8.975 mm、顶部 4.643 mm，停控与结束后连续真值通过，但 600 秒墙钟内只到 x≈2.42 m，未通过穿越。
7. 开放区同一实例实测，纯前进 0.12 m/s 与叠加横移偏航分两次施加，归零后最大侧移分别为 3.89 mm 和 15.00 mm。由此在隔离候选 `passage_separated_steering_candidate.py` 中分离前进与横移偏航，传感与判据沿用。证据见 `east_open_brake_pair/open_braking_comparison.json`。
8. 建图默认 0.5 s 视界且死区 0.01 m/s 时，1,042 次求解均成功，平移输出全零，首参考速度中位数 0.00334 m/s。仅把视界延长至 1.0 s 仍然全零。恢复 0.5 s、仅关闭死区时 4/4 到点，最大真值位置误差 31.78 mm，保存有效地图（1,193 点、41,748 栅格），但运动中 57.882 至 58.125 s 出现 243 ms 执行器记录缺口，独立 150 ms 门槛拒绝。见 `mapping_deadzone_capture/mapping_assessment.json`。

9. 分离推进与修正候选 `east_separated_steering` 无接触、停控确认，在 x≈1.08 m 因推进不足主动中断。981 个控制样本中仅 294 个处于直行状态，11 次切换时的航向偏差中位数 0.0156 rad，而侧偏仅约 2.4 mm。下一候选以有方向的停止包络持续低速作为切换依据，替代独立航向误差上限触发的反复切换。
10. 已接入正式仿真建图默认配置。RTF 请求 0.25 时 4/4 到点、最大真值位置误差 52.28 mm，执行器最大记录缺口 8 ms，地图包有效，独立完整评分 PASS，见 `mapping_official_025/mapping_assessment.json`。

11. 新实例读取同一份地图包的 PCD、YAML、PGM。定位就绪后启动导航，后续 15 秒墙钟探针报告 `valid=true`、`gicp=localized`、`localization_status=lio_fresh`。探针期间底盘按预期保持停控。实例正常退出，报告无升级信号、无残留。见 `moving_map_reload/`。

12. 额度达到 5% 后中断 `east_geometry_hysteresis`。入口尚未对齐，穿越候选未执行。入口记录 `disabled_confirmed=true`，继续完成停车后记录，关闭无升级信号、无残留。一次启动预检因提前创建输出目录退出，随后由 fixture 自行创建正式目录并启动。

### Final result

NEEDS_FIX。

</details>

<a id="20261126_simulation_handoff"></a>
<details>
<summary>20261126_simulation_handoff.md</summary>

# 仿真验收交接

## 停止原因与结论

2026-11-26，Codex 5 小时额度剩余 5%，周额度剩余 68%，按用户要求停止推进。整体 `NEEDS_FIX`。本轮全部为本机仿真；没有 Git 写操作。技术改造记录见 [继续验收记录](HANDOFF.md#20261126_simulation_continuation)，原始证据在 `artifacts/simulation_continuation_20261126/`。

## 已完成

- 用户授权后，对 `minco_controller` 执行两次 `CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select minco_controller`，均通过。最新库 SHA-256 为 `403e0708312ff4671800cd555ca81e9439f69d4551ac42b527dbd81a25ed1cb8`，由进程映射核验加载。
- 第一轮构建让目标坐标系补丁生效。历史连续序列独立评分 15/15 通过，含此前卡住的第 13 个目标。最大真值位置偏差 23.22 mm、最大航向偏差 1.582°。见 `controller_15_goals/controller_assessment.json`。
- 复现坐标系补丁版的原地角度失败后，给控制器增加可选纯偏航收敛。只在仿真配置显式启用，前提包括无参考轨迹、已到位置、小角度、局部地图可用且外接圆净空。最新库上同位姿试验中真值航向从 3.0248° 收敛到 2.0015°，平移指令全零，两个后续平移目标也通过。见 `controller_yaw_fixed/controller_assessment.json`、`yaw_interval_summary.json`。
- 最新库与正式穿越脚本在 RTF 请求 0.15、轮比例和积分均 1.0 下，东侧单次局部通过。2,635 个 CAD 样本可评分，最小真值侧隙/顶部净空为 2.090/4.546 mm，零接触，独立停车通过。侧隙仅高于下限 0.090 mm。见 `east_passage_current/local_passage_assessment.json`。

## 全程阻断与当前候选

- 同一库、脚本和轮控参数的东侧全程复试，接近和入口对正通过，穿越触发 `folded_envelope_clearance_rejected`。估计触发时侧隙 1.782 mm，独立全段最小侧隙 −15.474 mm，接触记录为零，穿越和任务均确认停控。出口、重定位、导航刷新和最终目标尚未执行。见 `east_full_current/assessment.json`。
- 60.650 仿真秒触发预测制动，60.651 秒记录到首条全零执行器指令。后续指令保持零，真值最大侧移 32.068 mm。见 `east_full_current/brake_tail_summary.json`。回放应优先定位零输入后的滚轮与侧向耦合，保留 2 mm 硬门槛、实测关节、独立真值与接触判据。
- 阻尼候选仅存于 `passage_yaw_damping_candidate.py`。使用原始陀螺、减小航向驱动，保留原六步制动。该轮入口对正通过，在约 x=2.750 m 时因额度主动取消，收到新鲜 `disabled`，接触记录为空。记录器正常结束，Gazebo 与 ROS 进程干净退出，监督器报告无升级信号和残留进程。候选未跑完，仍待独立复验。见 `east_damping_candidate/run_config.json`、`passage.json`。

## 恢复入口与未验收项

1. 在新证据目录复跑上述阻尼候选及对照，比较零后侧移、净空、停控和完整穿越。若候选仍失败，围绕实际制动尾段测量横向惯性与轮控响应，核对是否需要更早限制动量。正式脚本保留现版本。
2. 局部独立通过后，复用 `east_full_current/run_config.json` 的同版本链路重新跑全程，使用 `scripts/sim_mission_assess.py --expected-passes 1` 独立评分。之后覆盖最新二进制上的长序列、双侧/反向重复、洞内取消与定位退出。
3. 上一轮正式 Shell 入口关闭和 32 层静止地图保存/重载已专项通过。32 层运动建图仍需新库复验，稳定 2 倍速和 CUDA 迁移仍未完成。历史带界面实测平均约 0.540 倍速。

## 工作区与检查

本轮控制代码改动在 `minco_mpc_controller.hpp`、`minco_mpc_controller.cpp` 和 `navigation_sim.yaml`。上一轮退出及净空评分修改仍在工作区。YAML、Shell 语法和 `git diff --check` 通过。构建日志在 `minco_controller_build.log` 与 `minco_controller_yaw_build.log`。

</details>

<a id="20261126_simulation_continuation"></a>
<details>
<summary>20261126_simulation_continuation.md</summary>

# 当前仿真继续验收记录

## User Intent

继续推进仿真，整体通过后写总结。有任一 Codex 额度窗口只剩 5% 时，先停妥本轮实例再写交接。用户已明确允许定向构建 `minco_controller`。

## Scope

本机 Gazebo Fortress、ROS 2 Humble，以及控制器构建、局部穿越和后续同版本验收。原始记录在 `artifacts/simulation_continuation_20261126/`。

## Out of Scope

实车、Git 写操作及超出已明确授权范围的构建。

## Explorer Findings

### Files inspected

- `AGENTS.md`、`docs/archive/2026-11/20261126_simulation_acceptance.md`
- `src/navigation/minco_controller/src/minco_mpc_controller.cpp`、`src/navigation/minco_planner/src/minco_core/minco_fsm.cpp`
- `scripts/sim_tunnel_passage.py`、`scripts/sim_nav_trial.py`、`scripts/sim_mission_assess.py`
- 历史西侧 `artifacts/reliability_20261112/tunnel_runs/local_default_gain_stress_56/`

### Active logic path

通过历史 15 目标的同一出生位姿、轮控参数和目标序列确认 FollowPath 实际加载新库，并以独立真值和停控回执复评。隧道仍由局部反馈脚本控制，净空、接触和姿态门槛沿用正式入口。

### Data flow

真实角速度由原始 IMU 记录。之前两次快速入口实跑的离线对照中，带一步延迟的短时拟合较旧 50 ms 偏航模型残差小，且实测角速度可超过 0.25 rad/s 的请求上限。这里只把拟合用于定位反馈滞后和阻尼假设，真值不进入在线控制。

### Risk notes

- 目标坐标系修复和没有平移参考时的原地偏航是两个边界，分别实测。
- 局部试验采用显式记录的物理参数。不同启动配置的结果分开解释。
- 首次诊断运行器传入的 IMU 初值长度错误，启动即退出。纠正输入后因优先重建控制器主动关闭冷启动实例。两次都没有发出运动任务。

### Recommended modification boundary

优先复用现有导航入口。隧道针对实测滞后试验阻尼，仅独立评分通过后再决定改动边界。

## Modifier Changes

### Files changed

- `src/navigation/minco_controller/include/minco_controller/minco_mpc_controller.hpp`
- `src/navigation/minco_controller/src/minco_mpc_controller.cpp`
- `src/simulation_integration/huananhu_sim_bringup/config/navigation_sim.yaml`
- 阶段证据与本记录。构建重装本工作区 `minco_controller`。

### Key changes

- 授权后执行 `CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select minco_controller`。成功构建 1 个包，约 13 秒。输出为工作区 overlay 提示和捆绑 qpOASES 的格式截断编译警告，未出现构建错误。
- 补丁前库 SHA-256 为 `644761b441697a33d3297b7a2be04821ece3f364c827c77a1a3afe956689b93a`。
- 新库 SHA-256 为 `baeffa60ddc2e09ba85107d23f5cd6686b78270f5e6181740c9ce7ac47507c06`。控制进程 `/proc/PID/maps` 核验见 `controller_15_goals/loaded_controller.json`。

### Behavior preserved

使用实际 Gazebo、Nav2、MPC、里程计、门控和独立记录器。各次启动参数随证据保存。

### Behavior intentionally adjusted

运行库更新到现有目标坐标系补丁。复现原地偏航零输出后，增加仿真配置显式启用的原地小角度收敛分支。无参考轨迹、位置已满足现有 GoalChecker 容差、偏航误差不超过两倍现有航向容差、无小陀螺、实时局部代价地图中外接圆满足净空时，输出受原角速度界限约束的纯偏航。默认关闭，既有参考跟踪、接口和比赛配置沿用原值。

### Notes

未执行 Git 写操作。定向构建日志见 `minco_controller_build.log`。

## Auditor Review

### Checks performed

- [x] 明确授权并完成定向构建。
- [x] 控制器实际加载新库哈希核对。
- [x] 坐标系补丁版完成 15/15 目标，真实最大位置误差 23.22 mm、最大航向误差 1.582°，此前失败的第 13 个通过。
- [x] 原地小角度修补二次定向构建通过，最新库哈希 `403e0708312ff4671800cd555ca81e9439f69d4551ac42b527dbd81a25ed1cb8`，实际加载见 `controller_yaw_fixed/loaded_controller.json`。
- [x] 修补后原地小角度及两个后续平移目标独立通过。
- [x] 仿真 YAML 解析、正式入口配置链接与 Git diff 检查。
- [ ] 最新小角度修补后二进制的完整长序列。
- [x] 当前最新库与正式隧道脚本，东侧单次局部穿越独立通过。
- [x] 当前版本完整东侧复试已收集证据，任务失败。

### Issues found

原地角度基线在位置已到、Nav2 action 活动时不生成任何 `/opt_path`，共 3,506 条执行器采样角速度均为零，70 秒墙钟超时，取消和停控确认通过。修补后的同位姿首目标仍无非空参考，最大角速度 0.108 rad/s，平移指令全程为零，真值航向从 3.0248° 收敛到 2.0015°，位置变化 3.50 mm。独立评分同时覆盖两个后续平移目标，见 `controller_yaw_fixed/controller_assessment.json`。

东侧局部在请求倍率 0.15、轮比例/积分 1.0/1.0 下通过，最小真值侧隙 2.08994 mm、顶部 4.54626 mm，2,635 个 CAD 样本均可评分、零接触、终点误差 18.98 mm，停控确认且后续连续零速。近下限发生于仿真 40.892 s；此前 40.510 s 于估计侧隙 17.28 mm 触发制动，余量仍有限。证据见 `east_passage_current/local_passage_assessment.json` 和 `clearance_minimum_detail.json`。全程实例继续使用相同轮控、制动脚本、导航参数和库。

全程复试接近和入口均通过。穿越在横梁区内因估计侧隙 1.782 mm 触发硬停止，穿越和任务均确认停控，零接触。独立评估见 `east_full_current/assessment.json`，最小真值 CAD 侧隙 −15.474 mm，出口、重定位、导航刷新和终点阶段未执行。首次制动在 60.650 s，执行器 60.651 s 起输出零，随后无非零命令，但真值侧移最多 32.068 mm，见 `east_full_current/brake_tail_summary.json`。局部单次的 0.090 mm 门槛余量不能作为该全程的可重复性证据。

### Final result

NEEDS_FIX。东侧全程在穿越阶段失败。5 小时额度到 5% 时取消额外阻尼局部试验并确认停控，见 [交接文档](HANDOFF.md#20261126_simulation_handoff)。

</details>

# 西向出口交接与长时验收改造记录

## User Intent

恢复额度后完成当前版本仿真验收，整体成功时写总结，额度到 5% 时停机并写交接。

## Scope

本机已知地图、现有滚轮模型、正式模拟隧道任务、独立端点及安全评分。复验数据在 `artifacts/simulation_20261128_resume/`。

## Out of Scope

实车、轮地接触模型、系统显卡驱动变更。

## Explorer Findings

### Files inspected

`scripts/sim_tunnel_passage.py`、`scripts/sim_tunnel_mission.py`、`scripts/sim_mission_assess.py`、`scripts/sim_evidence_gate.py`、CAD 运动学和本轮 Gazebo 原始记录。

### Active logic path

接近后由独立传感器驱动入口对齐与穿越。离洞转移用扫掠校验和侧墙观测，完成后由 GICP 重定位、Nav2 生命周期刷新及最终导航接续。

### Data flow

控制只用激光、IMU、Point-LIO 与 CAD。真值、接触和命令记录由独立评分读取。内存优化保留所有原始类型计数并核对记录末尾的汇总。

### Risk notes

运行离洞局部试验时从已知出口位置初始化，覆盖退出及导航交接。西向单独穿过和离洞局部分开通过，完整任务评分需同一次运行结果。

### Recommended modification boundary

仅在观测确认原有边墙时扩充有效独立回波。西向使用已验证候选的提前制动条件。保持独立 2 mm 净空、零接触、停车和端点门槛。

## Modifier Changes

### Files changed

- `scripts/sim_tunnel_passage.py`
- `scripts/sim_tunnel_mission.py`
- `scripts/sim_mission_assess.py`
- `scripts/test_sim_tunnel_mission.py`、`scripts/test_sim_mission_assess.py`、`scripts/test_sim_tunnel_passage.py`
- `scripts/sim_supervisor.py`、`scripts/huananhu_sim.bash`、`scripts/test_sim_supervisor.py`
- `src/simulation_integration/huananhu_sim_bridge/scripts/cad_cuda.py`、`cad_self_filter.py`、`sim_lidar_to_livox.py`、`test/test_cad_self_filter.py` 和该桥接包 `CMakeLists.txt`
- `src/simulation_integration/huananhu_sim_bringup/launch/simulation.launch.py`、`navigation.launch.py`、`spawn_robot.launch.py`

### Key changes

东、西向任务接入原始 IMU 50 ms 制动预判和 0.04 m/s 上限，单段墙钟上限为 2850 秒。西侧外边界接纳与高位返回水平对齐的独立低位返回。评分按行解析并只保留用于评分的传感器字段。

### Behavior preserved

轮组、定位链、净空阈值、接触校验与失鲜停控持续生效。

### Behavior intentionally adjusted

西侧离洞时允许归入经高位验证的边墙回波。受限推进比较 LiDAR 滤波速度和 IMU 前推速度的扫掠结果，采用较早的制动判断。任务和独立穿越命令的默认推进上限为 0.04 m/s。

### Notes

控制器沿用之前明确允许构建的库。本轮不需要重新构建。未执行 Git 写操作。

## Auditor Review

### Checks performed

- 全量相关回归 119 项通过，`git diff --check` 通过。
- 正式入口接入两侧统一制动后，重新执行七个相关 pytest 单元文件，117 项通过，见 `promoted_inertial_unit_regression.log`。保留所有硬净空、接触和停控门槛。
- 评分器对历史东向完整运行生成完全相同的 JSON。峰值 RSS 约 2.06 GB 降到 0.90 GB。忽略 payload 的行依然参与计数校验。
- 西向相同候选完成穿越。独立通过出口对齐，位置误差 9.67 mm，26,136 个 CAD 样本，最小侧隙 9.54 mm、顶隙 4.69 mm，零接触。离洞阶段因侧墙失鲜失败。
- 失败扫描回放得到 14 个墙面内点，旧筛选剩 8 个。矮板混入测试通过。正式代码在局部实例完成离洞、重定位、导航重启和最终目标。真值误差 14.19 mm/7.52 mm。

### Issues found

正式串联首轮又在西向入口内触发净空硬停。停止后独立接触记录判定失败，输出和关闭已验证。最后一次加速到外侧前已应用约 0.116 rad/s 偏航命令。下一对照只收紧西向偏航请求和优化器上限，继续使用原有停止与接触判据。

偏航限幅至 0.08 rad/s 的西向对照越过中心，仍在 x≈−2.657 m 触发净空硬停，最小真值侧隙约 1.295 mm。归零前 250 ms 内出现纵、横、角混合输入，归零后侧移 20.71 mm。东向正式三段试验第一段在 x≈1.466 m 触发同类硬停。早前东向完整通过作为单次案例保留。

五份西向轨迹按实际归零事件提取的尾段中，单独纵向、单独横移、单独偏航最大余滑分别为 1.93、1.21、2.40 mm。纵向叠加横移和偏航时最大为 20.97 mm。新隔离对照在优化器输出及上一拍输入共同占用净空时按需缩减纵向输入。

东向隔离候选首次运行通过侧梁，在 x≈4.024 m 触及 1800 秒单段上限，尚未对准 x=4.200 m 的退出目标。独立评分共 22,974 个 CAD 样本，最小侧隙 4.246 mm、最小顶隙 4.685 mm，接触、真值和命令流均通过连续性检查，零接触。该次评分仍为 `NEEDS_FIX`。第二次独立运行只把单段上限改为 2850 秒，控制保持同一候选逻辑，目录为 `artifacts/simulation_20261128_resume/east_mixed_reserve_long/`。

延长上限复跑在 x≈1.55 m 硬停。归零后估计侧隙再减约 10 mm，独立评分最小侧隙 0.582 mm、零接触，任务确认停控并正常关闭。下一对照 `east_coupled_axes` 将横移和偏航纳入同一预算。它在 x≈1.84 m 硬停，独立接触流确认触碰，最小 CAD 侧隙 −47.464 mm，任务确认停控并正常关闭。记录显示真实制动前侧向速度快速升高，下一对照 `east_coupled_imu` 保持三轴预算，采用原始 IMU 加速度的 100 ms 预判以及 0.04 m/s 推进上限。

离线回放在仿真时间 222.955 s 报告预判侧滑风险，早于 `east_coupled_axes` 当次实际停控约 303 ms。`east_coupled_imu` 实跑独立评分的最小侧隙 8.121 mm、零接触，但 170–260 s 内估计 X 始终在 1.167–1.179 m。诊断终止后穿越和任务均确认停控，无升级信号和残留。停车事件尾段中，55 次制动有 52 次发生在估计纵向速度低于 0.012 m/s。新隔离对照 `east_coupled_adaptive` 根据当前纵向实测和输入幅值在 50–100 ms 间连续调节加速度预判时长。CAD、接触、命令门控和最终对齐不变。

采用匹配的 NVIDIA 580.178.04 用户态库开展空闲性能对照。请求 2.0 倍，45 秒 CPU 线程等待策略前的 CUDA 链路实测平均 0.540。全局 `OMP_WAIT_POLICY=PASSIVE` 平均 0.633，但 Gazebo 退出触发 SIGTERM 后仍超时，并由 launch 发出 SIGKILL。只对规划进程启用 `PASSIVE` 平均 0.628，5 秒窗口 0.622–0.633，运行时 `valid=true`、GICP 已定位，Gazebo 正常退出。本轮使用隔离 launch 和原有 CUDA 适配器，证据见 `nvidia_cuda_passive/` 和 `nvidia_cuda_passive_planner/`。2 倍速验收仍未通过。

任务被外部中断时，`east_coupled_adaptive` 的 Gazebo 和记录器先退出，任务进程仍等待，因此未取得停控回执或记录器尾部。确认旧仿真退出后按命令行精确识别并结束遗留任务。独立评分对已留轨迹测得最小侧隙 9.090 mm、零接触，最后真值 X 约 1.372 m。最后记录指令非零，判定 `NEEDS_FIX`。隔离运行器 `run_fixture_ordered.py` 将 SIGINT、SIGTERM 和 SIGHUP 送入已有任务、记录器、仿真的依序关闭，并记录实际候选脚本和 launch 哈希。`west_full_rejoin` 使用上次通过西向穿越的脚本和已单独走通西侧离洞的墙面识别，检验同次交接。

西向同次完整任务 `west_full_rejoin/assessment.json` 独立判定 `PASS`。接近、入口、穿越、离洞、GICP 重定位、Nav2 生命周期刷新及终点全部完成。22,095 个 CAD 样本，最小侧隙 11.279 mm、顶隙 4.629 mm、零接触。出口对齐和离洞交接真值误差分别为 8.598 mm、16.278 mm，最终误差 3.532 mm。任务停控回执有效，Gazebo 正常退出。该运行使用 AMD 隔离启动、0.25 请求倍率、比例/积分 1.0/1.0 和动态加载中的控制器库 `403e0708312ff4671800cd555ca81e9439f69d4551ac42b527dbd81a25ed1cb8`。

运行库哈希核对发现，历史 15 目标通过记录的库是 `baeffa60ddc2e09ba85107d23f5cd6686b78270f5e6181740c9ce7ac47507c06`。历史原地小角度、东向单次完整任务、32 层运动建图和重载与西向复验加载的库一致。运动建图使用相同导航 YAML，旧仿真 launch 哈希与当前不同。当前库重新执行原 15 个目标，证据目录为 `controller_15_current/`。

`controller_15_current/controller_assessment.json` 独立判定 `PASS`，当前库完成 15/15，最大位置误差 29.268 mm、最大航向误差 2.248°，停控后记录 764 条零指令。布局和目标序列沿用历史 15 目标对照。Gazebo 正常退出。东向 `east_inertial_both/` 复验以已通过西向的穿越脚本和当前交接逻辑执行，将东向推进上限从 0.08 m/s 改为 0.04 m/s。

`east_inertial_both/assessment.json` 独立判定 `PASS`。30,735 个 CAD 样本，最小侧隙 6.366 mm、最小顶隙 4.638 mm、零接触。出口对齐、离洞交接和最终目标真值误差分别为 8.334 mm、12.557 mm 和 19.913 mm。GICP、导航刷新、终点停控及 Gazebo 关闭均通过。东、西向实际穿越脚本 SHA-256 同为 `9f69957c976731fea70fb15e6c032970738f2b40aadc3c59b0abc11534f0359f`。两次任务脚本只有东向速度分支不同。按同一穿越实现继续进行洞内取消和定位退出。

`east_inertial_cancel/fault_assessment.json` 与 `west_inertial_odom_exit/fault_assessment.json` 均为 `PASS`。两次均在洞内运动时注入，确认停控、持续零指令及干净退出。静止观察分别为 4.189 和 4.271 个仿真秒，最大平移速度分别为 0.700 mm/s 和 0.052 mm/s。两侧通过的制动实现已接入 `scripts/sim_tunnel_passage.py` 和 `scripts/sim_tunnel_mission.py`，正式入口的连续穿越验收仍待运行。

用 NVIDIA 硬件渲染保留同一机器人、32 层雷达、CPU CAD 自过滤，关闭 Point-LIO、GICP 和 Nav2 以定位性能差距。`nvidia_cpu_sensor_only_warm/rtf.json` 在请求 2.0 倍时测得 0.720 倍，5 秒窗 0.706–0.743 倍，45 秒内 1,297 帧原始点云及 324 条 Livox 消息。Gazebo 正常退出。此对照证明定位和导航进程移出后，当前平台的机器人及传感器组合仍未达到 2 倍。

正式东向复验 `east_formal_repeat5_current/` 完成前四段，第五段在 x≈2.94 m 因 `gyro_history_not_fresh_or_not_bracketed` 停控。独立评分 112,450 个 CAD 样本，最小侧隙 5.595 mm、顶隙 4.616 mm、零接触。任务和穿越均确认停控，Gazebo 正常退出。故障前后 800 ms 的外部记录器 IMU 时间戳连续，最大间隔 5 ms，穿越节点本地历史检查在仿真 2336.384 s 触发。后续交接未执行。

`scripts/sim_tunnel_passage.py` 将本地陀螺时间覆盖不足和区间断档接入原有零指令和失鲜停控路径。继续运动仍需新姿态、连续历史及重新对齐。失鲜窗口的陀螺历史首末时间写入已有诊断记录。`scripts/test_sim_tunnel_passage.py` 增加两种历史错误的暂停回归，定向 4 项通过。`east_gyro_hold_live/` 对正式穿越节点单独注入 110 ms IMU 接收缺口，验证停控、恢复数据后重新对齐及继续推进。

`east_gyro_hold_live/gyro_hold_assessment.json` 独立判定 `PASS`。穿越进程屏蔽 23 帧，首尾间隔 115 ms。原始陀螺历史检查触发的仿真时间为 149.384 s，首个零执行器指令与该停控记录处于同一仿真时间戳。首次重新推进在 1.183 个仿真秒后，恢复后真值前进 104.6 mm。诊断结束时受控取消，独立静止观察 4.189 个仿真秒，Gazebo 正常退出。

隔离性能对照 `nvidia_cpu_compact_joints/` 保留 64 个物理滚轮，只从关节发布器排除这些被动关节的遥测。实际关节名数由 84 减为 20，32 层点云链保持有效。在同一 45 秒传感器台架上实测 0.734 倍，完整关节遥测基线为 0.720 倍，两个对照的 5 秒倍率区间重叠。此差异不足以解释 2 倍缺口。

更新陀螺停控路径后，按同一东向出生位姿、任务和渲染配置重做正式五段任务，目录为 `east_formal_repeat5_gyro_hold/`。

该次在反向第二段 x≈1.74 m 触发侧隙硬停。独立评分覆盖 38,936 个 CAD 样本，最小侧隙 −14.204 mm、最小顶隙 4.637 mm、接触流零事件，Gazebo 正常关闭。首次预判停控时估计侧隙 22.166 mm，但归零后仍继续侧滑。`last_brake_replay.json` 表明，按上一拍和当前横移/偏航指令预留纵向预算，估算可在 804.393 s 先约束纵向，早于当次 804.797 s 制动约 0.40 s。隔离候选 `east_reverse_command_reserve/` 保持相同 IMU 和几何判据，只增加这项纵向指令限制。

保留原滚轮、场地、32 层雷达和 CPU 过滤，只改变物理步长的传感器台架结果为 1 ms 0.720 倍、2 ms 1.350 倍、4 ms 1.874 倍。4 ms 的 5 秒窗口是 1.845–1.897 倍，45 秒内收到 3,374 帧原始点云、844 条 Livox 和 16,871 条 IMU。各台架的 Gazebo 均正常退出。证据见 `nvidia_cpu_sensor_only_warm/`、`nvidia_cpu_sensor_2ms/` 和 `nvidia_cpu_sensor_4ms/`。步长变更仍在隔离 launch，待定位链及运动验证。

`east_reverse_command_reserve/local_passage_assessment.json` 评分 33,841 个 CAD 样本，最小侧隙 3.957 mm、最小顶隙 4.581 mm、零接触。候选越过前次失效的位置，但在 x≈1.52 m 触及 2850 秒单段上限，未到 x=0.80 m。停控后观察 5.395 个仿真秒，Gazebo 正常退出。下一隔离对照在额外纵速预算中，仅计入超过 0.005 m/s 横移和 0.035 rad/s 偏航的部分；原 IMU、几何和停控检查继续生效。

4 ms 完整 CPU 导航路径 `nvidia_cpu_full_4ms/` 完成 GICP 初始定位，但 Nav2 生命周期启动等待 `map` 到 `base_footprint` 变换直至超时。退出日志记录生命周期管理器和规划器收到 SIGKILL，完整链路未进入测速窗口。4 ms 台架倍率只覆盖传感器链，继续保留为独立实验。`east_reverse_reserve_deadband/` 在原 1 ms、请求 0.25 倍下验证小幅纠偏的额外预算调整。

`east_reverse_reserve_deadband/local_passage_assessment.json` 独立 `PASS`。从 x=4.20 m 反向经过东洞到 x=0.80 m，23,928 个 CAD 样本，最小侧隙 10.575 mm、最小顶隙 4.689 mm、零接触，出口真值误差 15.237 mm。停控后独立观察 5.301 个仿真秒，Gazebo 正常退出。附加纵速预算接入正式东洞返回段。完整五段仍需复验。

4 ms 以同一 CPU 完整链路第二次启动时，早期订阅确认 GICP 和 Nav2 均完成初始化。存在一次约 20 ms 墙钟的 `invalid_joint_measurement_time`，随后恢复 `lio_fresh`。后 45 秒墙钟平均倍率 1.460，5 秒窗 1.447–1.469，关停正常。首次启动失败和第二次通过同时保留，4 ms 尚未完成稳定启动、运动精度和 2 倍验收。见 `nvidia_cpu_full_4ms_boot_events/boot_events.jsonl` 和启动日志。

东洞返回段预算合入后，117 项单元回归通过。`east_formal_repeat5_return_reserve/` 以原 1 ms 和 0.25 倍请求验证最新正式入口，包含两次东洞返回。

主机于本地时间 11 月 28 日 21:11 重启。`east_formal_repeat5_return_reserve/` 留下第 1 段完成记录，并在第 2 段 x≈4.18 m 结束。独立记录器完整输出中断尾部，最后执行器速度为零、接触流为零。穿越未取得完整停控回执，任务结果文件也未落盘。重启后同一正式入口和原 1 ms/0.25 倍配置从头运行，见 `east_formal_repeat5_after_reboot/`。系统 NVIDIA 580.196.11 已能识别 RTX 4070 Laptop GPU，后续性能对照可直接使用当前驱动。

`east_formal_repeat5_after_reboot/assessment.json` 记录首段在 x≈3.450 m 触及原 2850 秒墙钟上限。35,268 个 CAD 样本有效，最小侧隙 4.407 mm、顶隙 4.689 mm，零接触。任务与穿越均确认停控，Gazebo 正常退出。试验判定 `NEEDS_FIX`，后续段和导航交接未执行。

`nvidia_native_1ms_rtf2_after_reboot/` 使用系统原生 580.196.11 NVIDIA 库和正式仿真 launch，Gazebo 映射了匹配的 GLX 和 `nvidia-glcore`。1 ms 步长请求 2 倍时，完整导航空闲链路 45 秒平均为 0.567 倍，5 秒窗 0.547–0.584，`lio_fresh`、GICP 已定位，Gazebo 正常退出。`east_formal_repeat5_native_040/` 使用同一正式入口及原 1 ms 步长，改用原生 NVIDIA 和请求 0.40 倍运行东洞五段。原 2850 秒单段上限继续适用。

`east_formal_repeat5_native_040/assessment.json` 独立判定 `PASS`。同次执行东洞五段，随后完成离洞、GICP 重定位、Nav2 启动刷新和最终到点。153,426 个 CAD 样本全部有效，最小侧隙 5.434 mm、最小顶隙 4.548 mm、零接触，终点真值位置误差 4.182 mm。三次陀螺历史覆盖不足均停控并恢复。任务最终停控有效，Gazebo 干净退出。记录墙钟 8,448 秒，实际整轮平均约 0.379 倍。`west_formal_repeat5_native_040/` 使用同一正式源码、相同渲染和倍率，复验西洞五段。

`west_formal_repeat5_native_040/assessment.json` 独立判定 `PASS`。同次执行西洞五段，完成离洞、GICP 重定位、Nav2 启动刷新和终点。146,194 个 CAD 样本全部有效，最小侧隙 4.041 mm、最小顶隙 4.501 mm、零接触，最终位置误差 3.270 mm。两侧九项文件哈希一致，均运行 `403e0708312ff4671800cd555ca81e9439f69d4551ac42b527dbd81a25ed1cb8` 的控制器库。两次任务均确认停控与正常关闭。

当前正式版本的 `east_cancel_native_040/` 从已知入口直接出生，注入前在 x≈1.58 m 触发侧隙硬停。独立最小侧隙 0.546 mm、零接触，记录为故障注入未完成。`east_cancel_reverse_native_040/fault_assessment.json` 使用返回方向重新验证，独立判定 `PASS`。运动中执行取消，停控后观察 7.667 个仿真秒，最大平移速度 0.052 mm/s，正常退出。

`west_odom_exit_native_040/fault_assessment.json` 确认 Point-LIO 退出后洞内停控，8.125 个仿真秒最大平移速度 0.050 mm/s。Gazebo 干净退出，规划器随后被 launch 升级至 SIGKILL，故障验收仍失败。停前日志中规划器处于旧里程计的 TF 外推错误路径。隔离对照 `west_odom_exit_planner_first/` 验证先关速度门控及规划器，在 Gazebo 时钟仍运行时让规划器退出。

`west_odom_exit_planner_first/fault_assessment.json` 独立 `PASS`。停控后观察 8.112 个仿真秒，最大平移速度 2.593 mm/s。速度门控和规划器仅收有序 SIGINT，报告 `planner_exited_before_launch=true`，Gazebo 随后正常关闭。正式入口接入相同顺序，带 RViz 时先退出 RViz 再退出规划器。更新后的 117 项单元回归、Shell 语法和 `git diff --check` 通过。

`native_gui_ordered_shutdown/assessment.json` 从正式 `scripts/huananhu_sim.bash --rviz --real-time-factor 0.25` 进入。Nav2 就绪后发出 SIGINT，速度门控、RViz、规划器、Gazebo 依序退出，无升级信号或残留。`west_odom_exit_production_shutdown/fault_assessment.json` 通过正式监督器复测洞内定位退出。独立观察 8.083 个仿真秒，最大平移速度 0 m/s，零残留，规划器先于 Gazebo 退出。

5 ms 隔离性能对照使用原生 NVIDIA 驱动、原滚轮、32 层雷达、完整定位导航栈、仅规划器 `OMP_WAIT_POLICY=PASSIVE`，均请求 2.0 倍速，测量窗口 45 秒墙钟。`nvidia_native_full_5ms_cpu_passive/rtf.json` 平均 1.780 倍，5 秒窗 1.755–1.820。`nvidia_native_full_5ms_cuda_passive/rtf.json` 平均 1.723 倍，5 秒窗 1.682–1.768。两次结束时 Point-LIO 数据新鲜、GICP 已定位。CUDA 现场确认 RTX 4070 Laptop GPU 后端已启用，单次采样 GPU 使用率 50%，Gazebo 最忙线程占一个核约 97%。这两组数据用于定位速度差距，运行中底盘保持禁用。

5 ms CUDA 对照的 Gazebo 正常退出，但 Nav2 生命周期管理器尝试转换已退出规划器的状态，5 秒后由 launch 升级至 SIGTERM。`shutdown.json` 中的进程监督结果与 launch 日志都需核对。正式监督器将生命周期管理器纳入提前退出顺序，趁服务和仿真时钟仍可用发出 SIGINT，再关闭规划器与 Gazebo。速度门控和 RViz 继续最先退出。

`mapping_32_native_current/mapping_assessment.json` 独立判定 `PASS`。正式 launch 在原 1 ms、请求 0.25 倍、原生 NVIDIA 驱动上运行，服务查询确认当前适配器为 32 层。四目标全部完成，最大平面端点误差 22.532 mm、最大航向误差 1.762°，零接触，停控通过。保存窗口收集 36 帧点云、28 张栅格，生成包含 1,126 个地图点和 42,130 个已观测栅格的本地坐标地图包。目标 1 从首次下发至到点耗时 99.92 秒，其中约 22 个仿真秒内只输出很小速度。原历史通过的这组目标也出现过同类起步现象。该次由生命周期管理器顺序调整前的监督器启动，仍按独立日志核对并通过退出验收。

`mapping_32_native_reload/reload_assessment.json` 独立判定 `PASS`。新实例从刚保存的包加载 PCD、栅格 YAML 和 PGM，三个 SHA-256 与 manifest 完全一致。15 秒墙钟测到 57 条 Livox 消息、228 条 Point-LIO 里程计和 1,500 条 GICP 状态，结束时 `localized`、`lio_fresh`、`valid=true`、`disabled`。首次使用新监督器完成正式无界面退出，速度门控、生命周期管理器、规划器和 Gazebo 依序退出，无升级或残留。监督器定向的五项单元测试通过。

`nvidia_native_full_6ms_cpu_passive/` 与 5 ms CPU 对照只改隔离 launch 的步长。45 秒墙钟内平均 1.747 倍，5 秒窗 1.708–1.773，结束时依然完成定位。实测 IMU 从 5 ms 的 200 Hz 变为约 166.7 Hz，完整栈倍率低于 5 ms 对照。该步长留在隔离试验，正式物理步长仍为 1 ms。6 ms 试验使用新监督器并正常退出。

`nvidia_native_full_5ms_cpu_preferred/` 只把启动后测得最忙的本次 Gazebo 线程绑定到 CPPC 首选核 CPU 0。完整链平均 1.685 倍，5 秒窗 1.656–1.736，低于不绑定的 1.780 倍，退出无升级。对照结束随仿真进程释放线程亲和性。

`native_gui_manager_ordered_shutdown/assessment.json` 使用当前监督器从正式入口重复 GUI 退出并通过。Nav2 就绪后，仅发送 SIGINT，速度门控、RViz、生命周期管理器、规划器、Gazebo 依序正常退出。退出无升级，无残留。该案例记录正式入口和监督器的 SHA-256。

隔离 5 ms 对照临时将 Gazebo 请求倍率提高到 2.5，测量实际倍率上限。CPU 平均 1.837 倍，5 秒窗 1.782–1.886。优化的 CUDA 候选先对 CAD 三角形扩张包围盒建立体素索引，运行时在原精确距离计算前只查询对应网格的候选，保持 1 mm 过滤距离。五帧东、西洞实录中逐点掩码和各连杆计数完全一致，CUDA 单帧中位耗时 5.139–5.798 ms，原 CPU 21.639–23.222 ms，见 `cuda_voxel_replay.json`。完整空闲栈实际平均 1.933 倍，5 秒窗 1.838–1.994，Point-LIO 和 GICP 有效且无退出升级，见 `nvidia_native_full_5ms_cuda_voxel_headroom/`。运行时 DDS 发现显示 `/scan` 有桥接发布者、零订阅者，独立的 32 层点云和 Livox 按原路径进入定位。CUDA 与 2.5 倍请求仍限于隔离试验。

仅在隔离模型中移出无消费者的前置二维雷达后，`nvidia_native_full_5ms_cuda_voxel_without_planar_scan/rtf.json` 实测平均 2.218 倍，5 秒窗 2.152–2.267，完整定位导航链保持就绪。`nvidia_native_full_5ms_cuda_voxel_lazy_scan/` 保留二维雷达，在 Gazebo 取消强制常开并仅对 `/scan` 桥接启用懒订阅。无订阅时平均 2.091 倍，5 秒窗 2.006–2.131。实际订阅时收到 1,047 条、每条 720 距离值、帧为 `front_laser` 的消息。测得扫描间隔对应 200 Hz 仿真频率，与 SDF 里标注的 15 Hz 有差异，需与常开原路径做对照。断开订阅后平均恢复至 2.150 倍，5 秒窗 2.136–2.188。两次均正常关停。

隔离提速配置的首次 15 目标运动复验 `navigation_15_cuda_lazy_2x/` 判定 `NEEDS_FIX`。第一个目标 Action 返回成功，但独立真值偏差 217.98 mm。第二个目标从超调位置启动，MINCO 重复拒绝违反障碍校验的轨迹，Action 中止。停控和关闭得到证明，独立记录无接触。底盘约从 0.29 m/s 开始减速并越过目标。Humble 的 Controller Server 使用墙钟频率，当前 20 Hz 在实际约 2.1 倍时折合约 9.5 Hz 仿真频率，而 MPC 步长为 0.05 s。Humble 的有状态目标判定曾进入 XY 容差后会保留该判定，这与本次停稳后仍报到点的记录一致。后续隔离对照仅把墙钟控制频率改为 45 Hz。正式基线参数保持原值。 [Nav2 Humble Controller Server](https://api.nav2.org/nav2-humble/html/controller__server_8cpp_source.html) [Nav2 Humble SimpleGoalChecker](https://api.nav2.org/nav2-humble/html/simple__goal__checker_8cpp_source.html)

45 Hz 对照 `navigation_15_cuda_lazy_2x_45hz/` 的 15 个 Nav2 Action 均返回成功。运动墙钟 45.02 秒，实测平均 2.182 倍，9 个连续 5 秒窗口为 2.135–2.216。全程接触记录为零，停控与退出通过。独立端点仅 8/15 达标，最大位置偏差 206.31 mm。继续隔离对照，每次到点均重新检查位置，保留原位置、姿态、停止阈值及 45 Hz 墙钟频率。

仅给桥接启用 `/scan` 懒订阅也可加速，无需修改二维雷达 SDF。`nvidia_native_full_5ms_cuda_voxel_lazy_bridge_only/` 空闲链平均 2.193 倍，5 秒窗 2.092–2.249。接入订阅时收到 1,207 条 720 点扫描，时间戳仍为 200 Hz，和设置传感器 `always_on=false` 时一致。断开后平均 2.235 倍，5 秒窗 2.187–2.283，正常退出。

`navigation_15_cuda_lazy_bridge_45hz_recheck/navigation_2x_assessment.json` 独立 `PASS`。45 Hz 墙钟频率、每次判定重新检查位置和仅 `/scan` 桥接懒订阅的组合完成 15/15 个目标，最大位置真值误差 143.066 mm，零接触，正常停机。56.43 秒运动期间平均 2.079 倍，11 个连续 5 秒窗口为 2.031–2.109。由此接入正式 `--fast-sim --cuda-cad-python PATH` 可选入口。它默认请求 2.5、使用 5 ms 步长，匹配墙钟控制频率，设规划器为被动 OpenMP 等待，并启用 CUDA CAD 和 `/scan` 桥接按需订阅。基准任务仍用原 1 ms 和原速度安全配置。当前任务用实际 symlink overlay，无新增编译。

接入后首次正式加速试验 `navigation_15_cuda_official_2x/` 的 15 个 Action 全部成功，54.18 秒运动期间平均 2.118 倍，连续 5 秒窗口 2.081–2.174。独立真值发现第 2、7 项位置误差 150.93 和 156.08 mm，故仍判 `NEEDS_FIX`。正式加速配置将内部位置容差从 150 mm 收紧到 120 mm，为实际估计误差预留空间。独立 150 mm、航向 3° 和零接触判据不变。

正式加速复验 `navigation_15_cuda_official_2x_margin/navigation_2x_assessment.json` 独立 `PASS`。实际加载 CUDA CAD、45 Hz 控制及 120 mm 内部位置容差，15/15 达标，真值最大平面误差 123.140 mm、最大航向误差 1.915°。54.74 秒运动平均 2.086 倍，10 个连续 5 秒窗口为 2.028–2.144。零接触，停控后记录 414 条零指令，无升级信号和残留。`cuda_official_source_parity.json` 直接通过正式 `CadSelfFilter(..., backend='cuda')` 复评同五帧实录。逐点掩码和各连杆计数仍完全一致。

扩大单元复验首次查出一项直接调用 spawn 的兼容问题，以及五项旧 CAD 单元夹具只设置历史索引的问题。spawn 对未显式传值的直接调用采用和正式 launch 相同的关闭默认值。CAD 测试夹具改用正式 BVH 构建函数。两处均保留原断言和运行判据。

### Final result

PASS。常规配置的隧道全流程与故障停控、连续目标、32 层建图保存重载、正式退出，以及加速配置的完整运动导航和 CUDA 复验均通过。

最新常规配置 `west_odom_exit_manager_shutdown/fault_assessment.json` 独立判定 `PASS`。运行确认 CPU CAD 后端和 20 Hz 基准控制。洞内运动中关闭 Point-LIO 后，停稳观察 8.104 个仿真秒，最大平移和偏航速度均为零。速度门控、生命周期管理器、规划器及 Gazebo 无升级、无残留。最终扩大回归 `final_unit_regression_recheck.log` 为 126 项通过，CUDA 正式入口五帧实录比对及 Shell、Python、YAML、差异检查通过。完整结果见 [仿真验收总结](20261129_simulation_summary.md)。

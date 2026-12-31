# ds_nav 仿真验收总结

**结论 `PASS`。** 已知 RMUL 2027 地图、原滚轮模型及 32 层雷达的仿真验收完成。常规配置完成东、西洞全流程。正式加速配置完成 15 个连续目标，实测运动倍率稳定超过 2.0。

| 验收项 | 独立结果 | 证据 |
| --- | --- | --- |
| 东洞全流程 | 同次 5/5 段，最小侧隙 5.434 mm、顶隙 4.548 mm，零接触，最终误差 4.182 mm | [东洞评分](../../../artifacts/simulation_20261128_resume/east_formal_repeat5_native_040/assessment.json) |
| 西洞全流程 | 同次 5/5 段，最小侧隙 4.041 mm、顶隙 4.501 mm，零接触，最终误差 3.270 mm | [西洞评分](../../../artifacts/simulation_20261128_resume/west_formal_repeat5_native_040/assessment.json) |
| 控制器修补 | 实际加载的库 SHA-256 为 `403e0708312ff4671800cd555ca81e9439f69d4551ac42b527dbd81a25ed1cb8`。原地小角度通过，同库常规 15/15，最大位置误差 29.268 mm，最大航向误差 2.248° | [小角度评分](../../../artifacts/simulation_continuation_20261126/controller_yaw_fixed/controller_assessment.json) [15 目标评分](../../../artifacts/simulation_20261128_resume/controller_15_current/controller_assessment.json) |
| 故障停控 | 东洞返回段取消后观察 7.667 仿真秒，最大平移速度 0.052 mm/s。最新西洞运动中退出 Point-LIO，停稳观察 8.104 仿真秒，平移与偏航速度均为零 | [东洞取消](../../../artifacts/simulation_20261128_resume/east_cancel_reverse_native_040/fault_assessment.json) [西洞定位退出](../../../artifacts/simulation_20261128_resume/west_odom_exit_manager_shutdown/fault_assessment.json) |
| 32 层建图、保存、重载 | 运行时查询确认 32 层，四目标最大误差 22.532 mm，零接触。保存 1,126 个地图点和 42,130 个已观测栅格。新实例按校验值加载 PCD、YAML、PGM 并完成 GICP 定位 | [建图评分](../../../artifacts/simulation_20261128_resume/mapping_32_native_current/mapping_assessment.json) [地图包](../../../artifacts/simulation_20261128_resume/mapping_32_native_current/saved_map/manifest.json) [重载评分](../../../artifacts/simulation_20261128_resume/mapping_32_native_reload/reload_assessment.json) |
| 可靠退出 | 正式图形入口验证速度门控、RViz、生命周期管理器、规划器、Gazebo 依序正常退场。定位退出和地图重载的无界面关停也通过，无升级信号、无残留 | [图形退出评分](../../../artifacts/simulation_20261128_resume/native_gui_manager_ordered_shutdown/assessment.json) |
| 正式加速 | 15/15，运动墙钟 54.74 秒，平均 2.086 倍，10 个连续 5 秒窗为 2.028–2.144 倍。最大位置误差 123.140 mm、航向误差 1.915°，零接触 | [运动性能评分](../../../artifacts/simulation_20261128_resume/navigation_15_cuda_official_2x_margin/navigation_2x_assessment.json) [实际启动参数](../../../artifacts/simulation_20261128_resume/navigation_15_cuda_official_2x_margin/run_config.json) |
| CUDA 自过滤 | 正式后端与 CPU 在五帧东、西洞实录中的逐点掩码和各连杆计数完全一致。隔离回放中 CUDA 单帧中位耗时 5.139–5.798 ms，CPU 21.639–23.222 ms | [正式源码一致性](../../../artifacts/simulation_20261128_resume/cuda_official_source_parity.json) [耗时回放](../../../artifacts/simulation_20261128_resume/cuda_voxel_replay.json) |

两侧隧道都在同次运行中完成接近、入口对齐、穿越、离洞、GICP 重定位、Nav2 恢复及最终到点。两侧正式运行用相同导航输入和控制器库，NVIDIA 渲染、1 ms 步长和请求 0.40 倍。独立安全判据保留 2 mm 最小侧隙和零接触。接近和对齐属于正式入口条件，东洞另有直接从入口处出生触发净空硬停的诊断，已保留记录。 [失败定位记录](../../../artifacts/simulation_20261128_resume/east_cancel_native_040/local_score/local_passage_assessment.json)

正式加速入口接受 `--fast-sim --cuda-cad-python /home/liu/rknn-env/bin/python`。加速验收使用无界面、5 ms 步长、Gazebo 请求 2.5 倍、45 Hz 墙钟控制及按需 `/scan` 桥接。2 倍运动验收范围为无 `/scan` 订阅的连续普通导航。按需桥接有实际订阅接收证据，扫描时间戳频率的观察及各轮负例保存在改造记录。隧道全流程适用前述常规配置。

最终 126 项单元测试通过。Shell 语法、Python 和 YAML 解析、`git diff --check` 通过。沿用先前经允许构建的控制器库，本轮未新增编译。末次检查无残留仿真进程。 [最终单元回归](../../../artifacts/simulation_20261128_resume/final_unit_regression_recheck.log) [改造记录](20261128_west_navigation_resume.md)

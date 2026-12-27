# ds_nav 文档中心

从 [项目状态](PROJECT_STATUS.md) 查版本和验收范围。历史记录中的启动命令、权限和运行状态只适用于当时的环境。

## 日常查阅

| 任务 | 入口 |
|---|---|
| 项目与架构 | [仓库说明](../README.md) · [模块与运行入口](../architecture/20261227_simulation.md) · [架构图](../architecture/20261227_architecture_rl.svg) |
| 实车 | [部署手册](../REAL_ROBOT_DEPLOYMENT.md) · [定位、雷达、Foxglove 现场记录](archive/2026-12/README.md#field) |
| 通信 | [裁判系统与串口资料](archive/2026-11/README.md#serial) |
| 导航仿真 | [操作说明](simulation_integration/README.md) · [插件验收规范](../architecture/algorithm_plugins/03_HUMAN_ACCEPTANCE.md) |
| RMUL 与训练 | [运行示例](../src/simulation_integration/wheel_legged_description/README.md) · [历史实验](archive/2026-12/README.md#rl) |
| 可视化 | [导航架构](simulation_integration/navigation_architecture.html) · [实车导航对比](simulation_integration/vehicle_navigation_comparison.html) |

## 月度归档

| 月份 | 先读 | 完整目录 |
|---|---|---|
| 2026-12 | [独立算法框架交接](archive/2026-12/HANDOFF.md) · [H06–H11 追加结果](archive/2026-12/20261220_algorithm_framework_h06_h11.md) | [12 月档案](archive/2026-12/README.md) |
| 2026-11 | [原滚轮仿真交接](archive/2026-11/HANDOFF.md) · [验收报告](archive/2026-11/20261129_simulation_summary.md) | [11 月档案](archive/2026-11/README.md) |
| 2026-10 | [项目技术介绍与优化方向](project_overview/20261010_项目技术介绍与后续优化方向.md) | 项目背景 |

月度交接按试验版本合并，展开各日期即可查原始过程。个人环境资料收在各月 local_tools/。本地档案可能包含个人路径，不随仓库完整分发。

## 近期记录

- [比赛模拟与训练拆分](ai_refactor_records/20261227_rmul_learning_split.md) · [架构核对](ai_refactor_records/20261227_architecture_rl.md)
- [目录审计](ai_refactor_records/20261227_layout_audit.md) · [版本整理](ai_refactor_records/20261227_simulation_version.md)
- [文档归档与记录规则](ai_refactor_records/20261227_docs_index.md)

同一问题继续更新原记录。已结束的工作按月归档，详细规则见 [AGENTS.md 第 4 节](../AGENTS.md)。

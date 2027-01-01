<!-- Modified by DS_Nav contributors from Walker152/navi_minco_bit @ 8288b752. See UPSTREAM.md. -->
# DS_Nav

**面向 RoboMaster 哨兵的 ROS 2 导航、比赛仿真与策略实验**

[English](README.en.md) · [旧版 README 与技术手册](docs/legacy/README.md) · [变更记录](CHANGELOG.md) · [上游与引用](UPSTREAM.md) · [参与贡献](CONTRIBUTING.md)

DS_Nav 从北京理工大学追梦战队导航组的 [BIT RoboMaster Sentry Navigation](https://github.com/Walker152/navi_minco_bit/tree/8288b7520ecb635bb27f16b0d49e3cf304f37a72) 衍生而来。在原有导航工程的基础上，本仓库扩展了仿真接入、独立导航执行器、轮腿配置、3v3 规则环境和策略训练工具。这里的代码、说明和实验结果由衍生仓库维护，不代表上游团队发布或认可本版本。

如果你想看一次比赛如何被记录和回放，可直接运行下方的 CPU 示例。如果你要研究点云如何转换成底盘指令，请从[导航技术手册](docs/legacy/README.md)开始。两条路径的验证范围不同。

![DS_Nav 固定种子 3v3 规则仿真回放初始画面，红蓝双方各三个角色](media/rmul-replay.png)

*图为本仓库回放程序的初始帧。来自下方 1 秒示例，种子 27。屏幕上的比赛时钟是规则设定，不是本次测试的运行时长。*

## 按任务查找入口

| 我想做什么 | 从哪里开始 | 如何理解结果 |
| --- | --- | --- |
| 理解双雷达定位、建图与规划 | [Point-LIO](src/perception/Point-LIO) → [ROGMap](src/perception/rog_map) → [MINCO](src/navigation/minco_planner) → [控制器](src/navigation/minco_controller) | 继承的导航基线及后续适配，算法归属见[引用指南](UPSTREAM.md) |
| 接入仿真器或研究导航执行 | [仿真集成](docs/simulation_integration/README.md) · [执行器](src/algorithm_framework/ds_navigation_executor) | 查看仿真桥、地图、规划与执行链路的区别 |
| 调整轮腿模型 | [模型与配置说明](src/simulation_integration/wheel_legged_description/README.md) | 模型参数需针对实物重新核对 |
| 复现比赛和检查规则 | [场地与角色](rmul/arena.py) · [规则](rmul/rules_2027.py) · [回放](rmul/rmul_replay.html) | 规则层复现用于排查状态和事件 |
| 研究决策与训练 | [团队环境](learning/team_env.py) · [PPO](learning/ppo.py) · [训练说明](architecture/20261227_simulation.md) | 单独评估策略，训练收益不能直接推断实车表现 |
| 部署到不同车辆 | [实车接入手册](REAL_ROBOT_DEPLOYMENT.md) · [配置和诊断](docs/legacy/README.md) | 先核对外参、坐标系、网络、速度限制与急停条件 |

## 无需实车的快速体验

首次了解本项目，可以先运行一秒钟的 3v3 规则仿真，再打开本地回放。此路径不需要 ROS、Gazebo、GPU 或机器人。在 Linux 上使用 Python 3.10 和独立虚拟环境。已有仓库时，可在 `main` 根目录跳过前两行。

```bash
git clone --branch main --single-branch https://github.com/zhefu-666/DS_Nav.git ds_nav
cd ds_nav
python3 -m venv /tmp/ds-nav-venv
source /tmp/ds-nav-venv/bin/activate
unset PYTHONPATH
python -m pip install -r requirements-headless.txt
python -B -m pytest -q tests/test_package_layout.py
python -B scripts/sim_rmul_3v3.py --duration 1 --seed 27 --output /tmp/ds-nav-demo
```

用浏览器打开 `/tmp/ds-nav-demo/replay.html`。同目录的 `frames.jsonl` 记录每帧状态，`match_report.json` 汇总比赛结果。该示例用于确认程序入口和回放链路工作正常，不验证六套独立导航栈或实车性能。详见[仿真与训练边界](README.en.md#what-the-demo-checks)。

## 如何核对改动

[上游快照](UPSTREAM.md)保留了原始导航系统的贡献记录。[变更日志](CHANGELOG.md)逐项链接后续提交，可对照文件差异和测试判断改动范围。历史提交数量包含上游工作，不能用作个人原创工作量。

本仓库的 `main` 用于公开文档与集成，`simulation` 用于仿真开发，`static-maps` 保存历史版本。请在报告中记录实际使用的分支、提交、参数与测试环境。

## 许可、科研引用与反馈

根目录保留上游 [Apache License 2.0](LICENSE)。嵌入代码、子模块、论文和数据可能适用不同条款。[来源与许可清单](UPSTREAM.md)列出了已识别的依赖、待核实项及引用示例。使用上游方法时请直接引用相应原始论文和软件，使用本仓库扩展时另记 DS_Nav 版本。

[提交复现问题](https://github.com/zhefu-666/DS_Nav/issues) · [贡献要求](CONTRIBUTING.md) · [软件引用元数据](CITATION.cff)

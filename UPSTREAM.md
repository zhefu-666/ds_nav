# 来源、署名与再分发核对 / Provenance and attribution

[中文](README.md) · [English](README.en.md) · [变更记录](CHANGELOG.md)

## 直接上游 / Direct upstream

DS_Nav is a downstream adaptation of **BIT RoboMaster Sentry Navigation**, credited to the Beijing Institute of Technology RoboMaster team. The source baseline is [Walker152/navi_minco_bit](https://github.com/Walker152/navi_minco_bit/tree/8288b7520ecb635bb27f16b0d49e3cf304f37a72). This page records provenance and known review items. It does not relicense any component.

- 原工程署名为北京理工大学追梦战队导航组，原文联系人为喻衡。参见[上游 README](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/README.md)和[贡献历史](https://github.com/Walker152/navi_minco_bit/commits/8288b7520ecb635bb27f16b0d49e3cf304f37a72/)。原团队名称用于说明来源，不表示其维护或认可 DS_Nav。
- 迁移前已核对共同提交 `8288b7520ecb635bb27f16b0d49e3cf304f37a72`，上游当时的 `master` 与本仓库历史中的该提交完全相同。根目录 [LICENSE](LICENSE) 与该快照相同。该快照根目录未发现独立 NOTICE。
- [从基线到本次文档整理前的差异](https://github.com/zhefu-666/DS_Nav/compare/f3bd66f7e0afef9231b8fb6a69ebd1bf4f88e73c...9ee769e761a64404a62830a052da3ae78fad94f2)包含新增代码、文档、资源与历史文件调整。它只说明文件变化，不是原创性或著作权证明。
- 原 README 中对哈尔滨工业大学（威海）[刘谨博](https://github.com/LiuJinbo1027)及中国科学技术大学[《2025 赛季哨兵技术报告》](https://bbs.robomaster.com/article/803727?source=1)的致谢和架构参考，保留在[导航手册](docs/legacy/README.md)中。
- [仿真子模块](.gitmodules)另指向 [Walker152/nav-simulation](https://github.com/Walker152/nav-simulation/tree/be40e3dbf0c493db17e5d6f019697c2399546fa0)。发布包含该模块的镜像前请独立检查其条款。

2027-01-01，DS_Nav 将上游 1499 条提交归入导入快照 `f3bd66f7e0afef9231b8fb6a69ebd1bf4f88e73c`，保留上游文件、许可证及署名。导入者仅负责快照导入。战队后续提交保留原作者、时间及合并关系，提交 ID 已变化。旧克隆请先备份本地修改，再重新克隆，避免合并旧历史。

## 学术引用 / Research citations

Choose references according to what you actually ran. A DS_Nav citation alone does not credit the original methods. Report the revision, hardware or simulator, seeds, configuration and measurement protocol. Do not present the upstream team's measurements as independent reproductions.

| 使用内容 | 可核对的第一手资料 |
| --- | --- |
| 激光惯性里程计 | [Point-LIO](https://github.com/hku-mars/Point-LIO) · [本地实现与 LOAM 声明](src/perception/Point-LIO/LICENSE) |
| 机器人中心占据栅格与场景建图 | [ROG-Map / SUPER 及作者提供的论文引用](https://github.com/hku-mars/SUPER) |
| MINCO 轨迹优化 | [Wang, Zhou & Gao, Geometrically Constrained Trajectory Optimization for Multicopters](https://arxiv.org/abs/2103.00190) · [GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) |
| 导航与任务编排 | [ROS 2](https://docs.ros.org/en/humble/) · [Navigation2](https://github.com/ros-navigation/navigation2) · [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) |
| 传感器与控制求解器 | [Livox SDK2](https://github.com/Livox-SDK/Livox-SDK2) · [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) · [qpOASES](https://github.com/coin-or/qpOASES) |
| 使用 PPO 训练 | [Schulman et al., Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347) · [本项目训练入口](learning/ppo.py) |

**报告写法示例**（请替换方括号，只保留实际使用的部分）

> 实验基于北京理工大学追梦战队导航组的 BIT RoboMaster Sentry Navigation（Walker152/navi_minco_bit，8288b752），采用 DS_Nav 衍生版本 [完整提交号] 的 [具体模块]。在 [环境与参数] 下运行 [命令与种子]，测得 [结果]。本文工作为 [具体修改、对照和测量]。算法原理及上游实现另列参考文献。

软件引用见 [CITATION.cff](CITATION.cff)。报告中请补上实际提交链接，并区分原作者、移植者与本次实验人员。

## 许可核对 / License review

根许可文本见 [Apache License 2.0](LICENSE)，尤其是第 4 节。分发前请保留适用的版权、专利、商标和归属声明，附带许可文本，在修改文件中标明变更，并处理适用的上游 NOTICE。以下按仓库现有声明列出线索，不表示所有代码、模型和素材都受同一许可覆盖。

**需人工核实后再决定分发范围**

- IKFoM [目录许可](src/perception/Point-LIO/include/IKFoM/LICENSE)包含 GPL v2 文本，嵌套的 [esekfom.hpp](src/perception/Point-LIO/include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp)另含香港大学和作者的文件级声明。需结合具体来源与使用文件核实适用条款。
- [ros_interfaces](src/ros_interfaces/package.xml) 声明 GPL 3.0，[qpOASES](src/navigation/minco_controller/third_party/qpOASES/LICENSE) 为 LGPL 2.1 文本。打包源码、链接库、二进制及容器前，请分别检查适用的源码提供、链接与再分发义务。
- 表中 TODO 是原包元数据的空缺，不据此替权利人指定许可。地图、网格、纹理、训练数据和模型权重需要单独确认来源和授权。引用论文不等于获准复制其中的图表。
- 已有许可和署名文件保留原文。以下清单不覆盖每个源文件头、外部运行时依赖或未随仓库分发的资产。

### 包清单原文 / Declared package metadata

| package.xml | 声明 |
| --- | --- |
| [src/decision/bt_manager/package.xml](src/decision/bt_manager/package.xml) | TODO: License declaration |
| [src/navigation/communication/package.xml](src/navigation/communication/package.xml) | TODO |
| [src/navigation/minco_controller/package.xml](src/navigation/minco_controller/package.xml) | Apache-2.0 |
| [src/navigation/minco_planner/package.xml](src/navigation/minco_planner/package.xml) | TODO: License declaration |
| [src/navigation/navi2_bringup/package.xml](src/navigation/navi2_bringup/package.xml) | TODO: License declaration |
| [src/perception/Point-LIO/package.xml](src/perception/Point-LIO/package.xml) | BSD |
| [src/perception/dbscan_cluster/package.xml](src/perception/dbscan_cluster/package.xml) | TODO |
| [src/perception/dual_lidar_calibration/package.xml](src/perception/dual_lidar_calibration/package.xml) | Apache-2.0 |
| [src/perception/icp_relocalization/package.xml](src/perception/icp_relocalization/package.xml) | Apache-2.0 |
| [src/perception/livox_ros_driver2/package.xml](src/perception/livox_ros_driver2/package.xml) | MIT |
| [src/perception/msg_convert/package.xml](src/perception/msg_convert/package.xml) | Apache-2.0 |
| [src/perception/rog_map/package.xml](src/perception/rog_map/package.xml) | BSD |
| [src/ros_interfaces/package.xml](src/ros_interfaces/package.xml) | GPL 3.0 |
| [src/simulation_integration/huananhu_sim_bridge/package.xml](src/simulation_integration/huananhu_sim_bridge/package.xml) | Apache-2.0 |
| [src/simulation_integration/huananhu_sim_bringup/package.xml](src/simulation_integration/huananhu_sim_bringup/package.xml) | Apache-2.0 |
| [src/simulation_integration/huananhu_sim_plugins/package.xml](src/simulation_integration/huananhu_sim_plugins/package.xml) | Apache-2.0 |
| [src/simulation_integration/huananhu_sim_resources/package.xml](src/simulation_integration/huananhu_sim_resources/package.xml) | Apache-2.0 |
| [src/utils/pcd2ele/package.xml](src/utils/pcd2ele/package.xml) | TODO: License declaration |
| [src/utils/pcd2esdf/package.xml](src/utils/pcd2esdf/package.xml) | TODO |
| [src/utils/pcd2pgm/package.xml](src/utils/pcd2pgm/package.xml) | MIT |

### 随附的许可证与作者文件 / Bundled files

- [src/navigation/minco_controller/third_party/qpOASES/AUTHORS](src/navigation/minco_controller/third_party/qpOASES/AUTHORS)
- [src/navigation/minco_controller/third_party/qpOASES/AUTHORS.txt](src/navigation/minco_controller/third_party/qpOASES/AUTHORS.txt)
- [src/navigation/minco_controller/third_party/qpOASES/LICENSE](src/navigation/minco_controller/third_party/qpOASES/LICENSE)
- [src/navigation/minco_controller/third_party/qpOASES/LICENSE.txt](src/navigation/minco_controller/third_party/qpOASES/LICENSE.txt)
- [src/navigation/minco_planner/include/cereal/external/LICENSE](src/navigation/minco_planner/include/cereal/external/LICENSE)
- [src/navigation/minco_planner/include/cereal/external/rapidjson/LICENSE](src/navigation/minco_planner/include/cereal/external/rapidjson/LICENSE)
- [src/navigation/minco_planner/include/cereal/external/rapidjson/msinttypes/LICENSE](src/navigation/minco_planner/include/cereal/external/rapidjson/msinttypes/LICENSE)
- [src/navigation/minco_planner/include/cereal/external/rapidxml/license.txt](src/navigation/minco_planner/include/cereal/external/rapidxml/license.txt)
- [src/perception/Point-LIO/LICENSE](src/perception/Point-LIO/LICENSE)
- [src/perception/Point-LIO/include/IKFoM/LICENSE](src/perception/Point-LIO/include/IKFoM/LICENSE)
- [src/perception/livox_ros_driver2/3rdparty/rapidjson/license.txt](src/perception/livox_ros_driver2/3rdparty/rapidjson/license.txt)
- [src/simulation_integration/huananhu_sim_bringup/runtime/rendering/LICENSE](src/simulation_integration/huananhu_sim_bringup/runtime/rendering/LICENSE)

## 修改过的继承文件 / Modified inherited files

The list below covers tracked files modified in place between the upstream baseline and the pre-documentation snapshot linked above. The links lead to the downstream files. Source notices identify the adaptation, not ownership of the entire file. See Git history for the exact changes. New downstream files are listed in the comparison above.

- [.gitignore](.gitignore)
- [AGENTS.md](AGENTS.md)
- [CONTRIBUTING.md](CONTRIBUTING.md)
- [README.md](README.md)
- [build.bash](build.bash)
- [scripts/pcd.bash](scripts/pcd.bash)
- [scripts/ptp_sync.bash](scripts/ptp_sync.bash)
- [scripts/savemap.bash](scripts/savemap.bash)
- [src/decision/bt_manager/include/bt_manager/ros_interface.hpp](src/decision/bt_manager/include/bt_manager/ros_interface.hpp)
- [src/decision/bt_manager/launch/bt_manager.launch.py](src/decision/bt_manager/launch/bt_manager.launch.py)
- [src/decision/bt_manager/src/main.cpp](src/decision/bt_manager/src/main.cpp)
- [src/decision/bt_manager/src/ros_interface.cpp](src/decision/bt_manager/src/ros_interface.cpp)
- [src/navigation/communication/CMakeLists.txt](src/navigation/communication/CMakeLists.txt)
- [src/navigation/minco_controller/include/minco_controller/minco_mpc_controller.hpp](src/navigation/minco_controller/include/minco_controller/minco_mpc_controller.hpp)
- [src/navigation/minco_controller/src/minco_mpc_controller.cpp](src/navigation/minco_controller/src/minco_mpc_controller.cpp)
- [src/navigation/minco_planner/CMakeLists.txt](src/navigation/minco_planner/CMakeLists.txt)
- [src/navigation/minco_planner/include/minco_core/minco_planner.hpp](src/navigation/minco_planner/include/minco_core/minco_planner.hpp)
- [src/navigation/minco_planner/src/minco_core/minco_planner.cpp](src/navigation/minco_planner/src/minco_core/minco_planner.cpp)
- [src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp](src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp)
- [src/navigation/navi2_bringup/CMakeLists.txt](src/navigation/navi2_bringup/CMakeLists.txt)
- [src/navigation/navi2_bringup/launch/navigation2.launch.py](src/navigation/navi2_bringup/launch/navigation2.launch.py)
- [src/navigation/navi2_bringup/launch/navigation_launch.py](src/navigation/navi2_bringup/launch/navigation_launch.py)
- [src/navigation/navi2_bringup/launch/slam.launch.py](src/navigation/navi2_bringup/launch/slam.launch.py)
- [src/navigation/navi2_bringup/package.xml](src/navigation/navi2_bringup/package.xml)
- [src/navigation/navi2_bringup/params/sentry1.yaml](src/navigation/navi2_bringup/params/sentry1.yaml)
- [src/perception/Point-LIO/CMakeLists.txt](src/perception/Point-LIO/CMakeLists.txt)
- [src/perception/Point-LIO/include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp](src/perception/Point-LIO/include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp)
- [src/perception/Point-LIO/launch/livox_pointlio_intra_process.launch.py](src/perception/Point-LIO/launch/livox_pointlio_intra_process.launch.py)
- [src/perception/Point-LIO/launch/single_livox_pointlio_intra_process.launch.py](src/perception/Point-LIO/launch/single_livox_pointlio_intra_process.launch.py)
- [src/perception/Point-LIO/src/laserMapping.cpp](src/perception/Point-LIO/src/laserMapping.cpp)
- [src/perception/icp_relocalization/CMakeLists.txt](src/perception/icp_relocalization/CMakeLists.txt)
- [src/perception/icp_relocalization/config/gicp_relocalization.yaml](src/perception/icp_relocalization/config/gicp_relocalization.yaml)
- [src/perception/icp_relocalization/include/gicp_ros_interface.hpp](src/perception/icp_relocalization/include/gicp_ros_interface.hpp)
- [src/perception/icp_relocalization/include/gicp_utils.hpp](src/perception/icp_relocalization/include/gicp_utils.hpp)
- [src/perception/icp_relocalization/launch/gicp_relocalization.launch.py](src/perception/icp_relocalization/launch/gicp_relocalization.launch.py)
- [src/perception/icp_relocalization/package.xml](src/perception/icp_relocalization/package.xml)
- [src/perception/icp_relocalization/src/gicp_ros_interface.cpp](src/perception/icp_relocalization/src/gicp_ros_interface.cpp)
- [src/perception/icp_relocalization/src/gicp_utils.cpp](src/perception/icp_relocalization/src/gicp_utils.cpp)
- [src/perception/rog_map/include/rog_map/prob_map.h](src/perception/rog_map/include/rog_map/prob_map.h)
- [src/perception/rog_map/src/rog_map/prob_map.cpp](src/perception/rog_map/src/rog_map/prob_map.cpp)
- [src/ros_interfaces/CMakeLists.txt](src/ros_interfaces/CMakeLists.txt)
- [start.bash](start.bash)

# H11 执行器任务接口与 H10 后台退出改造记录

## User Intent

移除独立算法执行器的 Nav2 运行和构建依赖，保持任务状态机、试验报告和安全行为。修复非交互后台启动时 launch 继承忽略信号的问题。用户明确授权隔离 CMake 构建、pytest 和 A–E dry-run。

## Scope

仅涉及独立算法执行器、仿真客户端的算法分支、仿真录包话题与输入清单、仿真私有兼容头、监督脚本和回归测试。证据目录为 `artifacts/algorithm_framework_20261220/h11_h10_checks/`，下文的日志名均相对该目录。

## Out of Scope

未修改 `start.bash`、`sentry1.yaml`、`src/navigation/`、`src/perception/rog_map/`、只读评估或证据门禁。没有使用工作区 install 前缀，也没有执行安装、Git 写操作、实车运行或完整 Gazebo 任务。保留工作区原有 `live_projection.py` 修改和历史失败证据。

## Explorer Findings

### Files inspected

核对执行器和 CMake、两个 trial、算法 runner、隧道接管调用、监督脚本和测试。只读核对 MINCO 的 `smac_planner_2d_simple.{hpp,cpp}`、ROGMap 的构建配置和 `rog_map_core/config.hpp`、Humble 参数声明实现及历史 H08 退出日志。

### Active logic path

原执行器仅用 Action 传输目标和结果。接受、终止、控制和规划结果回调各自维护 epoch、零速、控制权与超时。隧道算法分支通过 AlgorithmTrial 调用同一客户端。旧 runner 还录制 Action 状态。SMAC 只存储代价地图的共享指针并读取两个代价值，ROGMap 导出的依赖另含一个参数声明辅助函数。

### Data flow

算法客户端向 `/algorithm_sim/goal_pose` 发送 `std_msgs/String` JSON。请求示例如下。

```json
{"goal_id":"a17","frame_id":"map","position":[-4.4,0,0],"orientation":[0,0,0,1]}
```

ID 为 1–64 个 ASCII 字母、数字或下划线，两个客户端均生成 32 位 UUID 十六进制字符串。已接受的 ID 在本次执行器进程内不可复用。目标和状态话题均为可靠、非持久传输，深度分别为 10 和 32。状态话题 `/algorithm_sim/goal_status` 回传 `goal_id`、`status`、`reason`。REJECTED 立即结束请求。ACCEPTED 后只发一个 SUCCEEDED、FAILED 或 CANCELED 终态。报告继续映射到 4、6、5 以及 succeeded、aborted、canceled。

`/algorithm_sim/cancel_goal` 使用 Trigger 取消当前任务。Trigger 无请求字段，因此两个客户端调用同类型的 `/algorithm_sim/cancel_goal/g_<goal_id>`，防止迟到的取消误伤新任务。成功响应 message 为被取消目标的 ID。服务发现未完成时，客户端按稳态时钟等待，原有调用方的墙钟超时继续生效。服务确认和终态分别处理。

### Risk notes

历史 `h08_b_crossing_01/simulation.log` 出现五秒后升级 SIGTERM。修复前在父进程忽略 SIGINT 和 SIGTERM 的条件下，探针确认子进程也忽略两者。POSIX exec 保留忽略的信号处置，捕获中的处置会恢复默认。

### Recommended modification boundary

只给仿真目标私有包含目录。通过独立编译原始 ROGMap 源码避开共享包导出的依赖。协议只替换任务传输，保留规划与控制决策顺序。

## Modifier Changes

### Files changed

- `src/algorithm_framework/ds_navigation_executor/{executor.py,task_protocol.py,CMakeLists.txt}`
- `src/simulation_integration/ds_algorithm_compat/include/nav2_costmap_2d/{cost_values.hpp,costmap_2d_ros.hpp}`
- `src/simulation_integration/ds_algorithm_compat/include/nav2_util/node_utils.hpp`
- `scripts/{sim_algorithm_trial.py,sim_nav_trial.py,sim_algorithm_run.py,sim_supervisor.py}`
- `scripts/{test_sim_algorithm_contracts.py,test_sim_supervisor.py}`
- 本记录及上述构建与验证产物。

### Key changes

以带 ID 的任务协议替代 Action。拒绝包含原因且先于抢占。保留任务跟踪记录，录包改为请求和状态，并把兼容头纳入 SHA-256 清单。将原有测试的 Action 句柄及 Future 桩改为取消标志和状态发布断言，并增加拒绝、过期取消及信号继承回归。监督进程在 Popen 前安装两个捕获处理器，子进程经 exec 获得默认处置。保留 start_new_session、进程归属判断和兜底升级规则。

### Behavior preserved

原 Nav2 分支仍加载 NavigateToPose、连接 `/navigate_to_pose` 并查询 `/bt_navigator/get_state`。原试验字段、取消确认、墙钟超时、控制输入检查、抢占 FAILED/preempted、epoch、hold、重规划、零速、控制权释放和轨迹约束保持。没有调整速度、规划预算或评估阈值。

### Behavior intentionally adjusted

算法分支使用新话题及服务。SMAC 兼容头仅定义前置声明和 255、253 两个值。为兼顾框架目录零引用与原始 include 名，三个头放在仿真集成目录，只有两个 extras 目标私有引用。地图辅助头仅在参数尚未声明时调用 rclcpp 声明。H10 调整信号处理器安装时机。

### Notes

隔离构建使用找到的 `/home/liu/tdt-nav-kit`。未调用工作区 setup 或 install 目标。原生依赖有 qpOASES 格式截断、fmt 弃用及 PCL CMake 开发者警告，无构建失败。仓库忽略 `scripts/test_sim_algorithm_contracts.py` 和 docs 记录，本次均在工作区保留。

## Auditor Review

### Checks performed

- [x] 关键路径检查。实际执行器在 219 本机域对未就绪、错误坐标系、非有限位姿立即拒绝，空闲时拒绝取消，退出码 0。见 `executor_probe.log`。
- [x] diff 检查。git diff --check 通过，受保护路径无本次变更。另对新增和被忽略文件执行内容检查。
- [x] grep 检查。框架目录递归不区分大小写搜索 nav2 零命中。编译依赖中同名路径仅有三个私有头。CMakeCache 无 Nav2 项。三个 ELF 的 readelf -d 及 ldd 均无 Nav2、缺失库或工作区 install 依赖。见 `dependency_audit.json`、`readelf.txt`、`*.ldd`、`sha256.json`。
- [x] XML、launch、YAML 核对。未修改现有 launch、XML 或 YAML。A–E 配置均通过 dry-run，见 `dry_final_{a,b,c,d,e}.json`。
- [x] 回归检查。启用本次构建的库，契约 25 passed，无跳过。监督脚本 6 passed。见 `contracts_final.log`、`supervisor_tests.log`。
- [x] 隔离 ROS 2 通信。屏蔽 nav2_msgs 后，通过真实 DDS、模拟时钟和状态输入验证两套 CLI、抢占、拒绝、成功、全局与按 ID 取消、延迟服务发现及报告字段。见 `probe_final/`。另单独验证了默认客户端原 Action 和生命周期初始化，未发送默认导航目标。
- [x] 后台父进程忽略两种信号时，子进程探针两项均为 False。ros2 launch 启动的 9 个 demo_nodes_cpp talker 全部正常退出，约 0.31 秒，launch 返回 0，监督脚本按中断约定返回 130，remaining 为空，未升级。见 `background.log`、`background_shutdown.json`、`shutdown_probe.log`。
- [x] 已获用户明确构建许可。以下构建全部成功，见 `configure.log`、`build.log`。

```bash
B="$PWD/artifacts/algorithm_framework_20261220/build_isolated"
cmake -S src/algorithm_framework/ds_navigation_executor -B "$B" -DCMAKE_BUILD_TYPE=Release -DDS_ALGO_BUILD_EXTRAS=ON -DDS_TDT_ROOT=/home/liu/tdt-nav-kit -DCMAKE_INSTALL_PREFIX="$B/unused_prefix" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$B" --parallel 4 --target ds_algorithm_sim_native ds_algorithm_sim_search ds_algorithm_sim_map_host
DS_ALGORITHM_TEST_LIBRARY="$B/libds_algorithm_sim_native.so" OPENBLAS_NUM_THREADS=1 python3 -m pytest -p no:cacheprovider -q scripts/test_sim_algorithm_contracts.py
python3 -m pytest -p no:cacheprovider -q scripts/test_sim_supervisor.py
for p in a b c d e; do
  python3 scripts/sim_algorithm_run.py --dry-run --library "$B/libds_algorithm_sim_native.so" --profile "config/algorithm_framework/profiles/${p}_static_sim.yaml" --output "$B/../h11_h10_checks/dry_$p"
done
```

### Issues found

发现并处理了 ROGMap 传递依赖、旧录包话题、后台信号继承和不带 ID 的取消可能误伤替换任务的问题。没有重跑完整 Gazebo 或历史 H08 场景，旧 assessment 结果保留。

### Final result

PASS，范围限 H11 依赖、协议和本次指定检查，以及 H10 信号继承与隔离 launch 回归。完整任务和实车未验收。

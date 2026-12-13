#!/usr/bin/env bash
# SSH entry: mapping and prior-map navigation are mutually exclusive.
set -eo pipefail
mode="${1:-}"
if [[ "$mode" != mapping && "$mode" != navigation ]]; then
  echo 'Usage: bash scripts/real_robot.bash mapping|navigation'
  echo 'Environment: USE_RVIZ=false, NAV_PARAMS, NAV_MAP, GICP_CONFIG, FILTER_CONFIG'
  echo 'Mapping starts Point-LIO with PCD saving. Navigation requires running Point-LIO. Optional legacy navigation: NAV_SERIAL=rmul_v1, NAV_SERIAL_PORT=/dev/ttyACM0'
  echo 'Navigation defaults to EtherCAT. Set NAV_ECAT_MAX_SPEED_MPS to enable motion or NAV_SERIAL=off to disable communication.'
  exit 2
fi
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ ! -f "$workspace/install/setup.bash" ]]; then
  echo 'Missing install/setup.bash: install dependencies and build the workspace first.' >&2
  exit 1
fi
source "$workspace/install/setup.bash"
set -u
for config_env in NAV_PARAMS NAV_MAP GICP_CONFIG FILTER_CONFIG; do
  if [[ -n "${!config_env:-}" && ( "${!config_env}" != /* || ! -r "${!config_env}" ) ]]; then
    echo "$config_env must name a readable absolute file." >&2
    exit 1
  fi
done
case "${USE_RVIZ:-false}" in true|false) ;; *) echo 'USE_RVIZ must be true or false.' >&2; exit 2 ;; esac
serial_mode="${NAV_SERIAL:-}"
if [[ -z "$serial_mode" ]]; then
  if [[ "$mode" == navigation ]]; then
    serial_mode=ethercat
  else
    serial_mode=off
  fi
fi
case "$serial_mode" in
  off) ;;
  rmul_v1|ethercat)
    if [[ "$mode" != navigation ]]; then
      echo 'The selected NAV_SERIAL backend is only available in navigation mode.' >&2
      exit 2
    fi
    ;;
  *) echo 'NAV_SERIAL must be off, rmul_v1 or ethercat.' >&2; exit 2 ;;
esac
command -v tmux >/dev/null || { echo 'tmux is required.' >&2; exit 1; }
# Resolve installed resources before starting any processes.
packages=(navi2 point_lio livox_ros_driver2 rviz2 tf2_ros)
resources=(behavior_tree/navigate_to_pose_w_replanning_and_recovery.xml
           behavior_tree/navigate_through_pose_w_replanning_and_recovery.xml)
if [[ "$mode" == mapping ]]; then
  packages+=(slam_toolbox pointcloud_to_laserscan nav2_map_server)
  resources+=(scripts/savemap.bash params/slam.yaml config/slam.rviz)
else
  packages+=(icp_relocalization msg_convert minco_planner minco_controller
             nav2_bringup nav2_planner nav2_controller nav2_bt_navigator
             nav2_smoother nav2_behaviors nav2_waypoint_follower
             nav2_velocity_smoother nav2_lifecycle_manager spatio_temporal_voxel_layer)
  resources+=(params/sentry1.yaml config/our.rviz)
fi
if [[ "$serial_mode" == ethercat ]]; then
  packages+=(bt_manager)
fi
if [[ "$serial_mode" != off ]]; then
  packages+=(communication)
fi
for package in "${packages[@]}"; do
  ros2 pkg prefix "$package" >/dev/null || {
    echo "Missing installed ROS package: $package" >&2; exit 1;
  }
done
nav_share="$(ros2 pkg prefix --share navi2)"
for resource in "${resources[@]}"; do
  [[ -r "$nav_share/$resource" ]] || {
    echo "Missing installed resource: $nav_share/$resource; rebuild with the updated install rules." >&2
    exit 1
  }
done
if [[ "$serial_mode" == rmul_v1 ]]; then
  comm_prefix="$(ros2 pkg prefix communication)"
  if [[ ! -r "$comm_prefix/share/communication/launch/basic_nav_serial.launch.py" ||
        ! -x "$comm_prefix/lib/communication/basic_nav_serial" ]]; then
    echo 'Missing installed RMUL serial launch or executable.' >&2
    exit 1
  fi
fi
if [[ "$serial_mode" == ethercat ]]; then
  comm_prefix="$(ros2 pkg prefix communication)"
  ecat_profile="$comm_prefix/share/communication/config/fastdds_udp.xml"
  if [[ ! -x "$comm_prefix/lib/communication/ecat_nav_bridge" || ! -r "$ecat_profile" ]]; then
    echo 'Missing installed EtherCAT bridge or Fast DDS profile.' >&2
    exit 1
  fi
  ecat_speed="${NAV_ECAT_MAX_SPEED_MPS:-0.0}"
  if [[ ! "$ecat_speed" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
    echo 'NAV_ECAT_MAX_SPEED_MPS must be a nonnegative decimal number.' >&2
    exit 2
  fi
  if [[ "$ecat_speed" != *.* ]]; then ecat_speed+=".0"; fi
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTRTPS_DEFAULT_PROFILES_FILE="$ecat_profile"
fi
session=ds_nav_real
# One session for both modes prevents this entry from starting duplicate map TF publishers.
if tmux has-session -t "$session" 2>/dev/null; then
  echo "Session $session already exists; inspect it with: tmux attach -t $session" >&2
  exit 1
fi
# Refuse known external map publishers too; inability to inspect is an error.
nodes="$(timeout 10s ros2 node list)" || exit 1
if [[ "$nodes" == *slam_toolbox* || "$nodes" == *gicp_relocalization_node* || "$nodes" == *map_server* ]]; then
  echo 'Existing mapping/localization nodes detected. Inspect and stop the old mode first.' >&2
  exit 1
fi
if [[ "$serial_mode" != off ]] &&
   [[ "$nodes" == *communication_sentry* || "$nodes" == *basic_nav_serial* ||
      "$nodes" == *ecat_nav_bridge* ]]; then
  echo 'A chassis communication node is already running. Stop it before selecting a backend.' >&2
  exit 1
fi
if [[ "$mode" == mapping && "$nodes" == *livox_pointlio_container* ]]; then
  for param in pcd_save.pcd_save_en publish.scan_publish_en; do
    if [[ "$(timeout 5s ros2 param get /laserMapping "$param")" != 'Boolean value is: True' ]]; then
      echo "Existing Point-LIO needs $param=true at startup. Stop its launch and rerun mapping." >&2
      exit 1
    fi
  done
elif [[ "$mode" == mapping && ( "$nodes" == *laserMapping* || "$nodes" == *livox_driver_node* ) ]]; then
  echo 'Another sensor/LIO launch is running. Stop it before starting the mapping container.' >&2
  exit 1
elif [[ "$mode" == navigation && "$nodes" != *livox_pointlio_container* ]]; then
  echo 'Start the Point-LIO component container first (see README real-robot section).' >&2
  exit 1
fi
cd "$workspace"
# tmux servers may have been created before the ROS overlay was sourced.
# Explicitly load this workspace in every window instead of trusting server environment.
printf -v prefix 'cd %q && source /opt/ros/humble/setup.bash && source %q && ' "$workspace" "$workspace/install/setup.bash"
for ros_env in ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS MAP_OUTPUT_DIR DISPLAY XAUTHORITY; do
  if [[ -v "$ros_env" ]]; then
    printf -v env_value %q "${!ros_env}"
    prefix+="export ${ros_env}=${env_value} && "
  else
    prefix+="unset ${ros_env} && "
  fi
done
start_window() {
  local name="$1"; shift
  local command_text shell_command
  printf -v command_text '%q ' "$@"
  printf -v shell_command 'bash -c %q' "${prefix}exec ${command_text}"
  if ! tmux has-session -t "$session" 2>/dev/null; then
    tmux new-session -d -s "$session" -n "$name" "$shell_command"
    tmux set-option -t "$session" remain-on-exit on
  else
    tmux new-window -t "$session" -n "$name" "$shell_command"
  fi
}
if [[ "$mode" == mapping ]]; then
  if [[ "$nodes" != *livox_pointlio_container* ]]; then
    start_window pointlio ros2 launch point_lio livox_pointlio_intra_process.launch.py mapping_pcd:=true
  fi
  start_window mapping ros2 launch navi2 slam.launch.py "use_rviz:=${USE_RVIZ:-false}"
else
  gicp=(ros2 launch icp_relocalization gicp_relocalization.launch.py)
  [[ -z "${GICP_CONFIG:-}" ]] || gicp+=("gicp_config:=$GICP_CONFIG")
  # Navigation launch supplies the local STVL filter; config may be overridden independently.
  filter=(ros2 launch msg_convert cloud_registered_crop_filter.launch.py)
  [[ -z "${FILTER_CONFIG:-}" ]] || filter+=("config_file:=$FILTER_CONFIG")
  nav=(ros2 launch navi2 navigation2.launch.py "use_rviz:=${USE_RVIZ:-false}" use_cloud_filter:=false)
  [[ -z "${NAV_PARAMS:-}" ]] || nav+=("params_file:=$NAV_PARAMS")
  [[ -z "${NAV_MAP:-}" ]] || nav+=("map:=$NAV_MAP")
  start_window localization "${gicp[@]}"
  start_window cloud_filter "${filter[@]}"
  start_window navigation "${nav[@]}"
  if [[ "$serial_mode" == rmul_v1 ]]; then
    start_window communication ros2 launch communication basic_nav_serial.launch.py \
      rmul_v1:=true "port:=${NAV_SERIAL_PORT:-/dev/ttyACM0}"
  elif [[ "$serial_mode" == ethercat ]]; then
    start_window rmul_status ros2 launch bt_manager bt_manager.launch.py rmul_status_only:=true
    start_window communication ros2 run communication ecat_nav_bridge --ros-args -p "max_speed_mps:=$ecat_speed"
  fi
fi
echo "Started $mode. Inspect every window: tmux attach -t $session"
echo 'This is process startup only; verify localization and fresh inputs before sending goals.'
echo 'Before switching modes, stop each launch with Ctrl+C, verify nodes exited, then close the session.'

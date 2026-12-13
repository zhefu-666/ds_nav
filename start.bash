#!/bin/bash
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" || exit 1
source /opt/ros/humble/setup.bash
source ./install/setup.bash || exit 1

# Match the EtherCAT ROS 2 master before launching any ROS nodes.
communication_share="$(ros2 pkg prefix --share communication)" || exit 1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$communication_share/config/fastdds_udp.xml"
if [[ ! -r "$FASTRTPS_DEFAULT_PROFILES_FILE" ]]; then
  echo 'Missing EtherCAT Fast DDS profile. Build the communication package first.' >&2
  exit 1
fi
ecat_speed="${NAV_ECAT_MAX_SPEED_MPS:-0.0}"
if [[ ! "$ecat_speed" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  echo 'NAV_ECAT_MAX_SPEED_MPS must be a nonnegative decimal number.' >&2
  exit 2
fi
if [[ "$ecat_speed" != *.* ]]; then ecat_speed+=".0"; fi
nodes="$(timeout 10s ros2 node list --no-daemon --spin-time 2)" || exit 1
if [[ "$nodes" == *ecat_nav_bridge* || "$nodes" == *basic_nav_serial* ||
      "$nodes" == *communication_sentry* ]]; then
  echo 'A chassis communication node is already running.' >&2
  exit 1
fi

nav_args=()
gicp_args=()
for config_env in NAV_MAP NAV_PARAMS FILTER_CONFIG GICP_CONFIG; do
  if [[ -n "${!config_env:-}" && ( "${!config_env}" != /* || ! -r "${!config_env}" ) ]]; then
    echo "$config_env must name a readable absolute file." >&2
    exit 1
  fi
done
[[ -z "${NAV_MAP:-}" ]] || nav_args+=("map:=$NAV_MAP")
[[ -z "${NAV_PARAMS:-}" ]] || nav_args+=("params_file:=$NAV_PARAMS")
[[ -z "${FILTER_CONFIG:-}" ]] || nav_args+=("filter_config:=$FILTER_CONFIG")
[[ -z "${GICP_CONFIG:-}" ]] || gicp_args+=("gicp_config:=$GICP_CONFIG")

# PTP Sync
gnome-terminal -- bash -c "sudo ./scripts/ptp_sync.bash; exec bash"
sleep 8

# Driver + SLAM
# gnome-terminal -- bash -c "ros2 launch point_lio single_livox_pointlio_intra_process.launch.py; exec bash"
gnome-terminal -- bash -c "ros2 launch point_lio mixed_livox_pointlio_intra_process.launch.py; exec bash"
sleep 5

# ICP
gnome-terminal -- bash -c 'ros2 launch icp_relocalization gicp_relocalization.launch.py "$@"; exec bash' bash "${gicp_args[@]}"
sleep 1

# Cloud Crop Filter
# gnome-terminal -- bash -c "ros2 launch msg_convert cloud_registered_crop_filter.launch.py; exec bash"
# sleep 1

# Navigation2
gnome-terminal -- bash -c 'ros2 launch navi2 navigation2.launch.py "$@"; exec bash' bash "${nav_args[@]}"
# gnome-terminal -- bash -c "ros2 launch navi2 slam.launch.py; exec bash"
sleep 5

# Decision
gnome-terminal -- bash -c "ros2 launch bt_manager bt_manager.launch.py rmul_status_only:=true; exec bash"
sleep 3

# Communication
gnome-terminal -- bash -c   'ros2 run communication ecat_nav_bridge --ros-args -p "max_speed_mps:=$1"; exec bash'   bash "$ecat_speed"

# Rosbag record
ROSBAG_TOPICS=(
  /tf
  /tf_static
  /aft_mapped_to_init
  /global_costmap/costmap_raw
  /opt_path
  /opt_path_vis
  /astar_path_vis
  /recover_goal
  /mpc_predict_path
  /cmd_vel_mpc
  /sentry/behaivor_send
  /sentry/area_markers
  /cloud_registered_full
  /rog_map/occupied
  /rog_map/layer_value
  /rog_map/field
  /minco_control_points_vis
  /rog_map/layer_height_delta
  # /livox/lidar
  # /livox/imu_192_168_1_135
)
# gnome-terminal -- bash -c "mkdir -p ~/rosbag && ros2 bag record -o ~/rosbag/$(date +%Y%m%d_%H%M%S) ${ROSBAG_TOPICS[*]}; exec bash"

# Foxglove
# gnome-terminal -- bash -c "ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765; exec bash"

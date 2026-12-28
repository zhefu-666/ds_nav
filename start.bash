#!/bin/bash
set -eo pipefail

cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" || exit 1

# Strip /opt/MVS/lib* from LD_LIBRARY_PATH so libpcl_io uses system libusb-1.0.so.0
if [[ -n "${LD_LIBRARY_PATH:-}" ]]; then
  cleaned_ld=""
  IFS=':' read -ra _ld_parts <<< "$LD_LIBRARY_PATH"
  for _p in "${_ld_parts[@]}"; do
    [[ -n "$_p" && "$_p" != /opt/MVS/lib* ]] && cleaned_ld="${cleaned_ld:+${cleaned_ld}:}${_p}"
  done
  export LD_LIBRARY_PATH="$cleaned_ld"
  unset cleaned_ld _ld_parts _p
fi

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
ecat_speed="${NAV_ECAT_MAX_SPEED_MPS:-1.0}"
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

nav_args=("use_rviz:=${USE_RVIZ:-false}")
NAV_MAP="${NAV_MAP:-/home/rmconstruction/ds_nav_maps/nav_20261226_1628/map.yaml}"
GICP_CONFIG="${GICP_CONFIG:-$PWD/src/perception/icp_relocalization/config/gicp_nav3_startup.yaml}"
for config_env in NAV_MAP NAV_PARAMS FILTER_CONFIG GICP_CONFIG; do
  if [[ -n "${!config_env:-}" && ( "${!config_env}" != /* || ! -r "${!config_env}" ) ]]; then
    echo "$config_env must name a readable absolute file." >&2
    exit 1
  fi
done
[[ -z "${NAV_MAP:-}" ]] || nav_args+=("map:=$NAV_MAP")
[[ -z "${NAV_PARAMS:-}" ]] || nav_args+=("params_file:=$NAV_PARAMS")
[[ -z "${FILTER_CONFIG:-}" ]] || nav_args+=("filter_config:=$FILTER_CONFIG")

FOXGLOVE_ENABLE="${FOXGLOVE_ENABLE:-true}"
FOXGLOVE_PORT="${FOXGLOVE_PORT:-8765}"

LOG_DIR="/tmp"
RECOVERY_LOG="${LOG_DIR}/ds_nav_localization_recovery.log"
POINTLIO_LOG="${LOG_DIR}/ds_nav_pointlio.log"
GICP_LOG="${LOG_DIR}/ds_nav_gicp.log"
NAV2_LOG="${LOG_DIR}/ds_nav_nav2.log"
BT_LOG="${LOG_DIR}/ds_nav_bt.log"
ECAT_LOG="${LOG_DIR}/ds_nav_ecat.log"
FOXGLOVE_LOG="${LOG_DIR}/ds_nav_foxglove.log"

child_pgids=()
cleaning_up=0

cleanup() {
  if [[ "$cleaning_up" -eq 1 ]]; then
    return
  fi
  cleaning_up=1
  trap - INT TERM HUP EXIT

  if [[ "${#child_pgids[@]}" -gt 0 ]]; then
    echo "Stopping navigation and all child processes..."
    for pgid in "${child_pgids[@]}"; do
      kill -INT -- "-$pgid" 2>/dev/null || kill -INT "$pgid" 2>/dev/null || true
    done

    for _ in $(seq 1 15); do
      still_alive=0
      for pgid in "${child_pgids[@]}"; do
        if kill -0 -- "-$pgid" 2>/dev/null; then
          still_alive=1
          break
        fi
      done
      [[ "$still_alive" -eq 0 ]] && break
      sleep 0.2
    done

    for pgid in "${child_pgids[@]}"; do
      if kill -0 -- "-$pgid" 2>/dev/null; then
        kill -KILL -- "-$pgid" 2>/dev/null || kill -KILL "$pgid" 2>/dev/null || true
      fi
    done

    wait "${child_pgids[@]}" 2>/dev/null || true
  fi
}

on_signal() {
  cleanup
  exit 130
}

trap on_signal INT TERM HUP
trap cleanup EXIT

# PTP Sync (reuse systemd ds-nav-ptp.service if already active)
if systemctl is-active --quiet ds-nav-ptp.service 2>/dev/null; then
  echo "PTP sync already active via ds-nav-ptp.service, skipping manual start."
else
  echo "Warning: ds-nav-ptp.service is not active. Start PTP if needed: sudo ./scripts/ptp_sync.bash"
fi

echo "Starting headless navigation (RViz disabled; view remotely via Foxglove port ${FOXGLOVE_PORT})."
echo "Logs: $RECOVERY_LOG $POINTLIO_LOG $GICP_LOG $NAV2_LOG $BT_LOG $ECAT_LOG $FOXGLOVE_LOG"
echo "Press Ctrl+C to stop all navigation nodes."

# Driver + SLAM and dependent localization/navigation lifecycles
# setsid ros2 launch point_lio single_livox_pointlio_intra_process.launch.py >"$POINTLIO_LOG" 2>&1 < /dev/null &
setsid python3 -B "$PWD/scripts/nav_localization_recovery.py" \
  --gicp-config "$GICP_CONFIG" --carrier-file "/sys/class/net/${PTP_INTERFACE:-enp2s0}/carrier" \
  --log-dir "$LOG_DIR" --nav-args "${nav_args[@]}" >"$RECOVERY_LOG" 2>&1 < /dev/null &
recovery_pid=$!
child_pgids+=("$recovery_pid")

# Cloud Crop Filter
# gnome-terminal -- bash -c "ros2 launch msg_convert cloud_registered_crop_filter.launch.py; exec bash"
# sleep 1
# gnome-terminal -- bash -c "ros2 launch navi2 slam.launch.py; exec bash"
sleep 11
if ! kill -0 "$recovery_pid" 2>/dev/null; then
  echo "Localization recovery supervisor exited. See $RECOVERY_LOG." >&2
  exit 1
fi

# Decision
setsid ros2 launch bt_manager bt_manager.launch.py rmul_status_only:=true >"$BT_LOG" 2>&1 < /dev/null &
bt_pid=$!
child_pgids+=("$bt_pid")
sleep 3

# Communication
setsid ros2 run communication ecat_nav_bridge --ros-args -p "max_speed_mps:=$ecat_speed" >"$ECAT_LOG" 2>&1 < /dev/null &
ecat_pid=$!
child_pgids+=("$ecat_pid")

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
foxglove_pid=""
if [[ "$FOXGLOVE_ENABLE" == "true" ]]; then
  setsid ros2 launch foxglove_bridge foxglove_bridge_launch.xml "port:=$FOXGLOVE_PORT" >"$FOXGLOVE_LOG" 2>&1 < /dev/null &
  foxglove_pid=$!
  child_pgids+=("$foxglove_pid")
  echo "Foxglove bridge started on port $FOXGLOVE_PORT (PID: $foxglove_pid)."
fi

wait "${child_pgids[@]}" || true

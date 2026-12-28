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

communication_share="$(ros2 pkg prefix --share communication)" || exit 1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$communication_share/config/fastdds_udp.xml"
if [[ ! -r "$FASTRTPS_DEFAULT_PROFILES_FILE" ]]; then
  echo 'Missing EtherCAT Fast DDS profile. Build the communication package first.' >&2
  exit 1
fi

slam_args=("use_rviz:=${USE_RVIZ:-false}")
[[ -z "${AUTO_SAVE:-}" ]] || slam_args+=("auto_save:=$AUTO_SAVE")
[[ -z "${AUTO_SAVE_INTERVAL:-}" ]] || slam_args+=("auto_save_interval:=$AUTO_SAVE_INTERVAL")
slam_args+=("$@")

# PTP Sync (reuse systemd ds-nav-ptp.service if already active)
if systemctl is-active --quiet ds-nav-ptp.service 2>/dev/null; then
  echo "PTP sync already active via ds-nav-ptp.service, skipping manual start."
else
  echo "Warning: ds-nav-ptp.service is not active. Start PTP if needed: sudo ./scripts/ptp_sync.bash"
fi

POINTLIO_LOG="/tmp/ds_nav_slam_pointlio.log"
SLAM_LOG="/tmp/ds_nav_slam.log"
FOXGLOVE_LOG="/tmp/ds_nav_foxglove.log"
MAPPING_PCD="${MAPPING_PCD:-true}"
FOXGLOVE_ENABLE="${FOXGLOVE_ENABLE:-true}"
FOXGLOVE_PORT="${FOXGLOVE_PORT:-8765}"
echo "Starting headless mapping (RViz disabled; view on remote host via ROS 2 / Foxglove)."
echo "Logs: $POINTLIO_LOG , $SLAM_LOG , $FOXGLOVE_LOG"
echo "Auto-saved 2D maps directory: ${MAP_OUTPUT_DIR:-$HOME/ds_nav_maps}"
echo "3D PCD save enabled (MAPPING_PCD=${MAPPING_PCD}): src/perception/Point-LIO/PCD/scans.pcd (flushed on Ctrl+C)"
echo "Manual 2D save command (in another terminal): bash scripts/savemap.bash /map <map_name>"
echo "Press Ctrl+C to stop mapping."

child_pgids=()
cleaning_up=0

cleanup() {
  if [[ "$cleaning_up" -eq 1 ]]; then
    return
  fi
  cleaning_up=1
  trap - INT TERM HUP EXIT

  if [[ "${#child_pgids[@]}" -gt 0 ]]; then
    echo "Stopping mapping and all child processes (waiting up to 10s for PCD flush)..."
    for pgid in "${child_pgids[@]}"; do
      kill -INT -- "-$pgid" 2>/dev/null || kill -INT "$pgid" 2>/dev/null || true
    done

    for _ in $(seq 1 50); do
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

setsid ros2 launch point_lio livox_pointlio_intra_process.launch.py "mapping_pcd:=${MAPPING_PCD}" >"$POINTLIO_LOG" 2>&1 < /dev/null &
pointlio_pid=$!
child_pgids+=("$pointlio_pid")
sleep 5

setsid ros2 launch navi2 slam.launch.py "${slam_args[@]}" >"$SLAM_LOG" 2>&1 < /dev/null &
slam_pid=$!
child_pgids+=("$slam_pid")

foxglove_pid=""
if [[ "$FOXGLOVE_ENABLE" == "true" ]]; then
  setsid ros2 launch foxglove_bridge foxglove_bridge_launch.xml "port:=$FOXGLOVE_PORT" >"$FOXGLOVE_LOG" 2>&1 < /dev/null &
  foxglove_pid=$!
  child_pgids+=("$foxglove_pid")
  echo "Foxglove bridge started on port $FOXGLOVE_PORT (PID: $foxglove_pid)."
fi

wait "$slam_pid" "$pointlio_pid" || true

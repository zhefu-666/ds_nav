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

if ! systemctl is-active --quiet ds-nav-ptp.service 2>/dev/null; then
  echo 'Warning: ds-nav-ptp.service is not active.' >&2
fi

DS_NAV_PID_DIR="$(mktemp -d /tmp/ds_nav_console.XXXXXXXX)"
export DS_NAV_PID_DIR
console_pid=""
bridge_pid=""
cleanup() {
  trap - EXIT
  trap '' INT TERM HUP
  if [[ -n "$console_pid" ]]; then
    kill -INT "$console_pid" 2>/dev/null || true
    for ((i=0; i<120; ++i)); do
      kill -0 "$console_pid" 2>/dev/null || break
      sleep 0.1
    done
  fi
  # Recovery and launch jobs have their own sessions. Only target this run's groups.
  local groups=("$console_pid" "$bridge_pid") file pid
  for file in "$DS_NAV_PID_DIR"/*; do
    [[ -f "$file" ]] || continue
    pid="$(cat "$file" 2>/dev/null)" || continue
    groups+=("$pid")
  done
  for pid in "${groups[@]}"; do
    [[ "$pid" =~ ^[1-9][0-9]+$ ]] && kill -INT -- "-$pid" 2>/dev/null || true
  done
  sleep 3
  for pid in "${groups[@]}"; do
    [[ "$pid" =~ ^[1-9][0-9]+$ ]] && kill -KILL -- "-$pid" 2>/dev/null || true
  done
  wait || true
  for file in "$DS_NAV_PID_DIR"/*; do
    [[ ! -f "$file" ]] || unlink "$file"
  done
  rmdir "$DS_NAV_PID_DIR"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP

# Bash background jobs inherit ignored SIGINT. Restore it before starting ROS.
setsid env --default-signal=INT ros2 launch foxglove_bridge foxglove_bridge_launch.xml \
  "port:=${FOXGLOVE_PORT:-8765}" \
  send_buffer_limit:=2000000 \
  message_backlog_size:=64 \
  max_qos_depth:=2 \
  </dev/null >>/tmp/ds_nav_foxglove.log 2>&1 &
bridge_pid=$!
setsid env --default-signal=INT python3 -B ./scripts/foxglove_console_node.py \
  --workspace "$PWD" --nav-map "${NAV_MAP:-/home/rmconstruction/ds_nav_maps/nav_20261230_1605/map.yaml}" \
  --gicp-config "${GICP_CONFIG:-$PWD/src/perception/icp_relocalization/config/gicp_nav3_startup.yaml}" \
  --nav-params "${NAV_PARAMS:-}" --filter-config "${FILTER_CONFIG:-}" \
  --initial-speed "${NAV_ECAT_MAX_SPEED_MPS:-1.0}" --auto-start "${AUTO_START:-none}" \
  </dev/null >>/tmp/ds_nav_console.log 2>&1 &
console_pid=$!

echo "Foxglove console started (port=${FOXGLOVE_PORT:-8765}, auto_start=${AUTO_START:-none}, initial_speed=${NAV_ECAT_MAX_SPEED_MPS:-1.0} m/s)."
echo "Logs: /tmp/ds_nav_foxglove.log , /tmp/ds_nav_console.log"
echo "Connect remote Foxglove Studio to ws://<robot_ip>:${FOXGLOVE_PORT:-8765} and import src/navigation/navi2_bringup/config/ds_nav_foxglove_layout.json"
echo "Press Ctrl+C to stop."

wait -n "$bridge_pid" "$console_pid"

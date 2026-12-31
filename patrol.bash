#!/bin/bash
set -eo pipefail

cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" || exit 1

source /opt/ros/humble/setup.bash
source ./install/setup.bash || exit 1

communication_share="$(ros2 pkg prefix --share communication)" || exit 1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$communication_share/config/fastdds_udp.xml"

WAYPOINTS="${WAYPOINTS:-/home/rmconstruction/ds_nav_maps/nav_20261230_2352/patrol_waypoints.yaml}"

echo "Starting patrol with waypoints: $WAYPOINTS"
echo "Extra args supported: --loops N --wait SEC --start-index I --retries R"
echo "Press Ctrl+C to cancel active goal and stop patrol."

exec python3 -u ./scripts/patrol_waypoints.py --waypoints "$WAYPOINTS" "$@"

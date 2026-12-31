#!/usr/bin/env bash

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)" || exit 1

source /opt/ros/humble/setup.bash || exit 1
source "$project_dir/install/setup.bash" || exit 1

export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

/usr/bin/python3 "$project_dir/scripts/local_terrain_view.py" &
terrain_pid=$!
rviz2 -d "$project_dir/src/navigation/navi2_bringup/config/slam_dust_view.rviz" &
rviz_pid=$!

trap 'kill "$terrain_pid" "$rviz_pid" 2>/dev/null; wait "$terrain_pid" "$rviz_pid" 2>/dev/null' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
wait -n "$terrain_pid" "$rviz_pid"

#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
exec ssh -T -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
  -L 127.0.0.1:8766:127.0.0.1:8766 nuc-liu \
  'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=0 && exec python3 -B -' < foxglove_layers.py

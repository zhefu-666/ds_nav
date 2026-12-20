# Wheel-legged simulation model

Use the SDF for Ignition Fortress physics and the URDF for the kinematic tree.
The SDF origin is at floor level in the standing configuration. The URDF root is
the chassis center, 0.315 m above that plane when standing. Compression moves
each axle upward in the chassis frame. Floor-to-LiDAR height is 0.38 m minus
the mean leg compression in metres. Passive low-friction skids limit pitch.
This model does not implement dynamic balancing.

## RM arena (source tree only)

From the repository root, with Humble sourced and the existing native and
search libraries available, use a **new** output directory per run:

```bash
python3 -B scripts/sim_rm_arena_duel.py --blue F --red F --duration 26 --output /tmp/rm_duel_ff
python3 -B scripts/sim_rm_arena_duel.py --blue F --red B --red-spec huananhu_omni --output /tmp/rm_duel_fb
```

The runner fixes domain 219, localhost only, with a private Ignition partition.
It launches its own referee and tactics nodes. Do not start a second copy.
`F` drives physical wheels and slides. `B` uses its own MPC and a velocity
proxy with the omni footprint, not a roller dynamics model. Both use simulator
truth odometry and the static prior, without rendering or localization testing.
Each run saves the generated world, bridge, per-side planner traces and a
20 Hz `match_report.json`. The opening blocked probes are runner-only.

Within this isolated domain, `/<ns>/control_mode` (`std_msgs/String`) accepts
`manual` for takeover, `estop` for stop and `disabled` to relinquish control.
The executor acquires `auto` on its next accepted goal. Send fresh
`geometry_msgs/Twist` on `/<ns>/manual_cmd_vel` only in manual mode. Do not
publish directly to the actuator or joint command outlets.

For a separate referee-only test, `sim_rm_referee.py --robots blue_1 red_1`
consumes map-frame `/<ns>/base_odom`, chassis-relative `/<ns>/gimbal_cmd`
(`Vector3.z` yaw and `.y` pitch, radians), and `/<ns>/fire_cmd` (`Bool`, one
true pulse per shot). It publishes JSON strings on `/<ns>/referee_state` and
`/rm_referee/match_state`. The 2D hit test uses commanded yaw, four oriented
plate faces and the native map pixels; it does not model pitch, flight time or
physical projectiles. Cooling, healing near spawn, capture, and in-place
respawn use simulator rules, not the official competition protocol.

## Source-tree startup

Run from the repository root in separate ROS 2 Humble terminals. Use the same
private environment in each terminal, with no other robot, gate or clock bridge
in this domain and partition.

```bash
export ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=wheel_legged_local GZ_PARTITION=wheel_legged_local
export IGN_IP=127.0.0.1 GZ_IP=127.0.0.1
export SIM="$PWD/src/simulation_integration"
export IGN_GAZEBO_RESOURCE_PATH="$SIM/huananhu_sim_resources/models:$SIM/wheel_legged_description/models"
```

Start the world, then spawn the robot once. The RMUL floor is at z = 0.08 m.

```bash
ign gazebo -s -r --headless-rendering "$SIM/huananhu_sim_resources/worlds/rmul_2027_world.sdf"
```

```bash
ros2 run ros_gz_sim create -world default -file "$SIM/wheel_legged_description/models/wheel_legged_v1/model.sdf" -x -5 -y 0 -z 0.08
```

Start one instance of each process in its own terminal.

```bash
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$SIM/wheel_legged_description/bridge.yaml"
python3 "$SIM/huananhu_sim_bridge/scripts/sim_wheel_legged_adapter.py" --ros-args -p use_sim_time:=true
python3 "$SIM/huananhu_sim_bridge/scripts/sim_command_gate.py" --ros-args -p use_sim_time:=true
```

The gate still requires fresh estimated `/sim/base_odom`, `/sim/localization_valid`,
IMU and joint feedback. Supply a simulator localization source with the matching
map transform before sending tasks. The adapter estimates height only. It
never supplies localization validity or ground-truth odometry. Use the existing
manual and auto inputs to the gate. Only the adapter consumes gated velocity.
Manual operation holds the last height until a new height reference arrives.

For Profile F, run the standalone executor in that same environment with a
fresh trace path. The ordinary trial runner's non-dry mode spawns the legacy
robot and does not select this model.

```bash
python3 src/algorithm_framework/ds_navigation_executor/executor.py \
  --profile config/algorithm_framework/profiles/f_wheel_legged_sim.yaml \
  --library artifacts/algorithm_framework_20261220/build_isolated/libds_algorithm_sim_native.so \
  --run-id wheel_legged_local --trace "$(mktemp -d)/framework.jsonl"
```

# Wheel-legged simulation model

Use the SDF for Ignition Fortress physics and the URDF for the kinematic tree.
The SDF origin is at floor level in the standing configuration. The URDF root is
the chassis center, 0.315 m above that plane when standing. Compression moves
each axle upward in the chassis frame. Floor-to-LiDAR height is 0.38 m minus
the mean leg compression in metres. Passive low-friction skids limit pitch.
This model does not implement dynamic balancing.

## Competition CAD visuals

The previous open-source wheel-legged meshes have been removed from both
descriptions. All STL visuals now use real competition CAD from
[huananhu_demo](../huananhu_sim_resources/models/huananhu_demo/model.sdf).
Both files use absolute `file://` paths under
`/home/liu/ds_nav/src/simulation_integration/huananhu_sim_resources/models/huananhu_demo/meshes/`.
Update that prefix if the workspace moves.

Four aluminium tubes and the wiring cover form the chassis. Scaled tubes
and motor mounts represent the sliding supports. Each wheel uses the six
plates and two rows of rollers from the CAD wheel assembly, aligned with
the existing axle and scaled to a 70 mm radius. The rollers move with the
wheel. Contact still uses a single cylinder per wheel.

The original inertial parameters remain in place (6 kg chassis, two 0.5 kg
sliders, two 0.6 kg wheels and 0.2 kg payload, 8.40 kg total). The URDF
retains simplified upper-body primitives. The SDF retains 35 upper-body
CAD visuals.

Four AM02 panels and eight brackets attach to the chassis. The underslung
yaw assembly uses five parts including the GM6020. Sixteen pitch parts
include the friction wheels, camera and speed module. The side plates and
pivot adapters are scaled to span the existing joint offsets. The Mid-360
and cover sit on the fixed LiDAR mount.

The arena generator in `rmul/gazebo_backend.py` renames `barrel_17_42mm`
and writes its cylinder radius. That visual stays hidden with shadows off.
The launcher meshes provide the visible geometry. These changes leave the
physics, joint limits and sensor poses unchanged.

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

## Six folding Huananhu sentries on the RMUL 2027 field

Use `--all-sentry` for the custom six-sentry competition. All slots (1, 3, 7 on
both teams) have the same articulated chassis, 400 HP, 750 rounds, 100 W
limit, 260 heat limit and 30 heat/s cooling. Slot numbers remain simulation
addresses. The official roster differs. The older dual-sentry experiment below
remains available without this flag.

```bash
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1
base=$(mktemp -d)
python3 -B scripts/sim_rmul_3v3.py --all-sentry --red-bt press --blue-bt relay \
  --realism league --match-speed --gazebo --output "$base/fortress"
python3 -B scripts/sim_rmul_3v3.py --all-sentry --red-bt press --blue-bt relay \
  --realism league --match-speed --output "$base/fast"
python3 -B scripts/rmul_ppo.py --arena 3v3 --all-sentry --rounds 1 --matches 2 \
  --workers 1 --output "$base/selfplay"
python3 -B scripts/rmul_ppo.py --arena 3v3 --sentry-bt mix --rounds 1 --matches 6 \
  --workers 2 --output "$base/training"
```

- The team trees are `press`, `anchor` and `relay`. Training with `--sentry-bt mix`
  cycles all three and switches sides for each pair. Training uses the slower
  kinematic speed profile. Omit `--match-speed` for comparable evaluation.
  Load a trained team with `--all-sentry --red-team-policy PATH --blue-bt anchor`.
  The first three historical input bits still encode slots in order. Models
  saved before `huananhu_fold_v1` must be retrained for this roster.
- The slot 7 route crosses the tunnel. Slot 3 guards the ground approach
  because the raised deck has no ramp. All six have the same fold interlock.
  Replay displays the mechanism angle and estimated height. Check
  `posture_ready`, `roof_clearance_m`, `flywheel_fraction` and `launcher` in
  frames.jsonl. Clearance is relative to the nominal floor. A positive value
  does not establish safe physical clearance on hardware.
- Fortress drives the original CAD joints with feedback and uses gravity,
  simplified wheel contacts and a velocity-controlled base. The fast backend
  samples CAD support vertices along the commanded folding trajectory.
  Both use software projectile collision and referee events. Camera observations,
  friction, drag, spin-up and actuator response are simulation assumptions.
  The visualization is a 2D match replay. No hardware actuation is involved.

## Custom dual-sentry 3V3 on the RMUL 2027 field

Each side uses the same three simulator slots. This custom roster keeps the existing
topic names, control recording IDs and referee packet layout. Slot 1 carries a second
sentry, so these simulation IDs do not describe an official competition lineup.

| Slot | Role | Gazebo chassis | Initial HP | Initial ammo |
| --- | --- | --- | ---: | ---: |
| 1 | Omni sentry | Huananhu, one roof stripe | 400 | 750 |
| 3 | Infantry | Huananhu, three roof stripes | 350 | 0, buys at home |
| 7 | Wheel-legged sentry | wheel_legged_v1 | 400 | 750 |

Both sentries start ready with separate ammunition, heat, HP and cooldowns.
All six use the simulated 17 mm channel. Only infantry buys ammunition.
The 3V3 runner uses slots 1, 3, 7 in that order for red and then blue.
In match_report.json each robot records role and model. For the kinematic
backend model identifies the chassis profile only. The runner loads CAD in Fortress.

Run from the repository root with ROS 2 Humble sourced. Use a fresh output directory each time.
The league runner records 180 s of preparation, 15 s of self-checks and a 5 s lockout
on a virtual clock before the 300 s playing period. Policies and physics advance only
in play. The two-robot experiment and training defaults are unchanged.

```bash
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1
base="$PWD/artifacts/rmul_3v3_$(date +%Y%m%d_%H%M%S)"
python3 -B scripts/sim_rmul_3v3.py --output "$base/headless"
python3 -B scripts/sim_rmul_3v3.py --nominal --output "$base/nominal"
python3 -B scripts/sim_rmul_3v3.py --gazebo --output "$base/fortress"
python3 -B scripts/sim_rmul_3v3.py --race --autonomy --format bo2 \
  --red-chassis power --red-launcher burst \
  --referee-script config/algorithm_framework/simulation/rmul_referee_example.json \
  --output "$base/group"
```

- Open each replay.html locally. frames.jsonl contains trajectories, captures and damage events.
  The referee.jsonl file holds hexadecimal little-endian data payloads by robot and command ID.
  serial/*.bin adds 0xA5 headers, wrapping sequences and CRC8/CRC16. These are offline
  streams for the implemented messages. The NTP field is zero. Tactical packet delay
  and loss apply to observations. A main-module outage silences that seat's stream.
  match_report.json gives the final control degrees,
  damage, remaining HP and time-averaged damage. Short runs such as `--duration 30` have no
  winner unless a team loses all control degrees or receives a forfeit.
- Select the pregame button to review pregame.jsonl. Series use game_01, game_02, etc.
  and series.json. BO2 plays two valid games. BO3 continues until two wins.
  A void game is excluded. Both infantry slots accept hp or power chassis and cooling
  or burst launchers via the corresponding red and blue options.
- Referee scripts use one-based game and zero-based tick at 20 Hz. A timeout or
  official_pause uses preparation time. A pre_forfeit at tick 0 must be the only
  event in its game. Other rulings use playing time. The example covers module failures,
  a power trace, penalties and a collision. Attribution of intent remains manual.
- field.json identifies the STL used by the world and replay, its metric transform,
  tunnel layers and key heights. The floor and 18 SDF boxes remain the physics model.
  Headless motion uses a compact footprint and traversable highland decks. It checks
  tunnel height against both the box and the STL. Fortress also writes inspection.json
  for the six initial SDF envelopes, masses, armor counts and simulated 17 mm launchers.
- Optional `--rfid-height-mm 55` for 3V3 training, evaluation or matches enables a
  staggered 120 × 140 mm grid with a 70 mm offset. The centred layout, reader height
  and spherical 100 mm range are simulation assumptions. The default is rectangular
  detection. Compare raw cards and active in frames.jsonl for the two-second grace.
- Use `--seed` to vary shot dispersion. The optional `--red-policy-path` and
  `--blue-policy-path` load slot 7 intent logits and the trigger from a 19-input JSON or ONNX
  policy. The observation contains the nearest visible opponent and team control degrees.
  The old duel weights saw a different distribution. The competition mode uses its own
  waypoints, aim and trigger cadence, and forces a supply return while weak. Local
  takeover is opt-in and described below.
- Fortress requires a vacant localhost domain 219. It creates an isolated partition. Both
  wheel-legged sentries use physical wheels, the original command gates and height adapters.
  The omni sentry and infantry mount cad_base and four fixed wheel links from
  huananhu_sim_resources/models/huananhu_demo/model.sdf. They retain the shared simulated
  upper deck, velocity drive and compact collision box. CAD wheel contacts, roller dynamics
  and physical infantry climbing are omitted.
  The scenario uses measured simulator truth poses and route following, without localization,
  a learned low-level controller or full projectile dynamics. Command gates remain in force.
- The 3V3 CLI defaults to `--race`. Use `--no-race` for the former conservative limits.
  The match-only `--nominal` option disables race mode and is kinematics-only. Only the two simulated F
  sentries receive 1.2 m/s standing, 0.54 m/s crouched, 2 rad/s yaw, 1.2 m/s² linear
  and 5 rad/s² angular acceleration limits. The last value is a simulator tuning choice.
  The drive waits for both legs to compress before tunnel entry. Contact, tilt, timeout
  and feedback stops still apply. Fortress writes motion.csv with measured speed and
  joint-derived height alongside gated commands. The replay shows those measurements.

### Checking the six launchers

The 3V3 runner uses the existing per-robot yaw and pitch commands. Fortress reads both
joint positions from each robot's joint_states. It suppresses shots if feedback is
missing, invalid or more than 100 ms away from the corresponding simulated odometry.
Slot 7 also requires consistent leg feedback. Kinematics uses rate-limited joint
motion. The firing tolerances of 0.03 rad yaw and 0.01 rad elevation are simulation
settings. They do not change the referee's armor acceptance thresholds.

Open replay.html and slow the playback to 0.5×. The barrel follows joint feedback.
Yellow trails show projected flight segments and rings mark awarded damage.
Each robot shows rounds fired, damaging hits, heat and the current launcher state.

- In match_report.json, robots gives shots, hits, ammo and damage by robot.
  launcher_ticks counts referee ticks by state. Only fired consumes a round.
  tracking indicates alignment in progress, feedback indicates unavailable readings.
- In frames.jsonl, yaw and pitch are observed angles in radians with elevation positive
  upwards. aim holds the requested pair. traces stores the shooter and 3D segment ends.
  A shot can miss, be intercepted by terrain or another chassis, or register at an armor
  module without causing damage during immunity.
- In referee.jsonl, payloads retains the periodic data. The events list carries every
  immediate 0x0207 shot and 0x0206 local armor detection with robot, cmd and hex payload.
  The shot frequency is rounded to integer Hz, with zero for the first shot. Armor IDs
  0/1/2/3 denote front/left/rear/right in this model. The hit position is in millimeters
  from the lower left of the 140 × 55 mm plate viewed from outside.

Projectile flight is simulated by the 20 Hz referee with gravity and lateral dispersion.
It uses the first body intersected in each step and the field collision boxes. The model
omits drag, bouncing, detailed feeder mechanics and wheel spin-up. The original 1V1
runner retains its 2D hit test. Re-evaluate existing PPO weights when comparing results
with matches recorded before the launcher update.

### Six-agent PPO self-play

Use the same shell as above. Training requires CPU PyTorch and uses the headless race
model. Deployment only uses NumPy for inference. Pick a fresh directory for each run.

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 -B scripts/rmul_ppo.py --arena 3v3 --rounds 32 --matches 8 --workers 8 \
  --output "$base/train"
w="$base/train/actor_012.json"
python3 -B scripts/rmul_team_env.py --policy "$w" --pairs 24 --seed 201 \
  --output "$base/against_script.json"
python3 -B scripts/rmul_team_env.py --policy "$w" --opponent "$base/train/actor_000.json" \
  --pairs 24 --seed 201 --output "$base/against_initial.json"
python3 -B scripts/sim_rmul_3v3.py --race --red-team-policy "$w" \
  --blue-team-policy "$w" --output "$base/team_match"
python3 -B scripts/sim_rmul_3v3.py --gazebo --race --red-team-policy "$w" \
  --blue-team-policy "$w" --output "$base/team_fortress"
```

A shared actor selects an intent for each of the three roles every second. One team
learns against frozen snapshots with paired seeds and reversed sides. The referee runs at
20 Hz until a winner or 300 s. Role and state masks constrain approach, capture, flank
and recovery. Aim, fire, route following, purchasing and mandatory recovery remain scripted.
No demonstrations are required. The six rows in TeamEnv are red 1/3/7 then blue 1/3/7.
Each v1 row has 37 features and a four-entry action mask. Read the feature and action order
from the exported JSON. Use rmul-dual-sentry-v1 or rmul-dual-sentry-v2.
Retrain team weights for this roster. Previous 3V3 weights use different role features
even when the input widths match. The older duel weights are incompatible with the team interface.

Snapshots are saved at initialization and every four rounds, with the final actor in
policy.json. The example uses the round-12 checkpoint from the 32-round experiment.
Re-evaluate on fresh seeds when retraining. Omit one team flag for a scripted opponent.
A side accepts either a team actor or its legacy slot 7 policy. Gazebo uses physical
wheel feedback and wall-clock gates, so results can differ from the headless model.

### Individual decisions and simulator takeover

Use the shell and fresh `base` above. All seats can decide independently once per second.
With `--autonomy`, each seat uses its own actor, then its team actor, then role rules
in that order of preference. The rules consider health, ammunition and zone control.
`--keyboard`, `--control-script` and `--robot-policy` also enable the role fallback.
Omit these switches and `--autonomy` to keep the original route defaults.

```bash
python3 -B scripts/sim_rmul_3v3.py --race --keyboard --realism normal --seed 11 \
  --output "$base/live"
python3 -B scripts/sim_rmul_3v3.py --race --control-script "$base/live/controls.json" \
  --realism normal --seed 11 --output "$base/repeat"
python3 -B scripts/rmul_ppo.py --arena 3v3 --realism mixed --rounds 12 --matches 8 \
  --workers 8 --opponent-controls "$base/live/controls.json" --output "$base/varied"
python3 -B scripts/sim_rmul_3v3.py --practice --race --gazebo --realism stress \
  --robot-policy "red_1=$base/varied/policy.json" --robot-policy "blue_3=$base/varied/policy.json" \
  --control-script config/algorithm_framework/simulation/rmul_takeover.json --output "$base/scripted"
```

Use a terminal for live control. One operator holds one seat at a time. League
matches only allow infantry (keys 2 and 5) and show the selected side in the terminal.
Use `--practice` for all six seats and no preparation. Practice supports single games.

| Input | Effect |
| --- | --- |
| 1 / 2 / 3 | Select red omni sentry / infantry / wheel-legged sentry, initially stopped |
| 4 / 5 / 6 | Select blue omni sentry / infantry / wheel-legged sentry, initially stopped |
| W / A / S / D | Map up / left / down / right for the omni sentry and infantry. The wheel-legged sentry moves forward/back with W/S and turns with A/D |
| Q / E | Turn left / right. Wheel-legged turns are suppressed under the low roof |
| Z / X / C / V | Engage / hold / flank / return for supplies |
| Space / P | Stop and inhibit shots / release to automatic decisions after one zero-command tick |

Repeat movement keys within 250 ms to keep moving. Timeout stops the selected vehicle
and retains the seat. Aim and trigger remain automated during movement and tactical orders.
Mandatory states such as chassis lock and weakness take precedence. During normal completion,
controls.json saves tick, robot and command. Replay with matching policies, backend, seed
and settings. Headless runs are deterministic. The supplied sample contains scripted input.
PPO replays inputs only on the frozen opponent by role and mirrors map directions when
switching sides. Omit `--opponent-controls` for pure self-play.

3V3 training, evaluation and match commands default to `--realism league --race` with no RFID height override. It delays broadcasts by 100 or 150 ms
(mean 130 ms) with 0.5% simulated loss. The `poor_link` preset uses 200 ms and 3%.
Use the same overrides on all three commands. For the old 37-feature training environment,
select `--realism ideal`. The low-level Arena constructor keeps its ideal non-race defaults.
For non-ideal matches, speed_sigma controls a folded Gaussian loss below the nominal limit.
The referee still penalizes explicitly supplied overspeed events. The `normal` and `stress` presets in
config/algorithm_framework/simulation/rmul_realism.yaml simulate tactical observation
noise, limited field of view, dropped frames, delayed or missing team broadcasts,
traction variation and brief drive or feed interruptions. `mixed` samples a preset
per game. Non-ideal training exports a 45-feature v2 actor. Matches can mix v1 and v2.
The replay map can show the latest team or seat observations. The sidebar, referee,
automatic aiming and path following still use simulator state. This models tactical
uncertainty without rendering camera images or emulating serial hardware.

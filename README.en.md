# DS_Nav

**ROS 2 navigation, match simulation and policy experiments for RoboMaster sentries**

[中文](README.md) · [Archived README and navigation guide (Chinese)](docs/legacy/README.md) · [Changes](CHANGELOG.md) · [Attribution](UPSTREAM.md) · [Contributing](CONTRIBUTING.md)

This repository is a downstream adaptation of [BIT RoboMaster Sentry Navigation](https://github.com/Walker152/navi_minco_bit/tree/8288b7520ecb635bb27f16b0d49e3cf304f37a72) by the Beijing Institute of Technology RoboMaster team. The upstream project supplied the navigation baseline. DS_Nav extends the workspace with simulation integration, a separate navigation executor, wheel-legged robot profiles, match replay and policy training tools. This distribution is maintained separately and does not imply endorsement by the upstream team.

![Initial state of the six simulated actors in the DS_Nav replay](media/rmul-replay.png)

*Initial replay frame from the one-second CPU example below, seed 27. The match clock reflects the configured game length.*

## Run the headless demo

Use Python 3.10 on Linux. The explicit branch selects the current project even if your checkout would otherwise open the historical maps branch.

```bash
git clone --branch main --single-branch https://github.com/zhefu-666/DS_Nav.git ds_nav
cd ds_nav
python3 -m venv /tmp/ds-nav-venv
source /tmp/ds-nav-venv/bin/activate
unset PYTHONPATH
python -m pip install -r requirements-headless.txt
python -B -m pytest -q tests/test_package_layout.py
python -B scripts/sim_rmul_3v3.py --duration 1 --seed 27 --output /tmp/ds-nav-demo
```

Open `/tmp/ds-nav-demo/replay.html` in a browser. Compare the frame sequence in `frames.jsonl` with the final state in `match_report.json`. To inspect a longer match, increase the duration and use another output directory.

## What the demo checks

The [three regression tests](tests/test_package_layout.py) check that the headless environments load without ROS or PyTorch, that the older import paths still resolve to the same classes, and that the command can produce a report, frames and a replay from outside the repository directory.

The six simulated actors share a rules-based arena. This run does not exercise six independent ROS navigation stacks, establish localization accuracy or validate motion on a robot. The training environments use their own abstractions. See the [simulation and learning notes](architecture/20261227_simulation.md) for the entry points.

## Where to read the code

```mermaid
flowchart LR
  A[Dual LiDAR] --> B[Point-LIO] --> C[ROGMap and ESDF]
  C --> D[Path search and MINCO] --> E[SE2 MPC] --> F[Chassis interface]
  G[Referee data and behavior tree] --> D
  H[Headless arena] --> I[Match report and replay]
  J[Learning environments] --> K[PPO training]
```

| Question | Starting point |
| --- | --- |
| How are obstacles represented? | [ROGMap](src/perception/rog_map) |
| How does a path become a tracked trajectory? | [MINCO planner](src/navigation/minco_planner) and [MPC controller](src/navigation/minco_controller) |
| How do the match rules affect the actors? | [Arena](rmul/arena.py) and [rules](rmul/rules_2027.py) |
| How are team observations computed? | [Team environment](learning/team_env.py) |
| What does a hardware deployment require? | [Deployment guide in Chinese](REAL_ROBOT_DEPLOYMENT.md) |

The documented robot baseline uses Ubuntu 22.04, ROS 2 Humble and two Livox MID-360 units. The checked-in network addresses, coordinate frames, map origins and calibration values are vehicle-specific. Review the deployment guide before connecting actuators.

## Maintenance examples

- [Separating simulation from training](https://github.com/zhefu-666/DS_Nav/commit/02c0989a213dc73d59d858cec7606e74767e26a9) preserved the old entry points and added regression coverage.
- [Correcting simulated projectile speed](https://github.com/zhefu-666/DS_Nav/commit/dc4231020a115295f96a4e4bd29131e091accb65) aligned a rule across training, evaluation and matches.
- [Simulation integration notes](docs/simulation_integration/README.md) describe the ROS integration and its test boundaries.

If you reproduce a failure, include the revision, seed, command and a small sanitized output sample in an issue. Reports from other robot configurations are especially useful when they identify which calibration or timing assumptions changed.

## Attribution and reuse

The [upstream record](UPSTREAM.md) identifies the shared revision, bundled licenses and unresolved package metadata. The [change log](CHANGELOG.md) links to downstream work. Use the upstream papers for the methods, cite the upstream software for its implementation and identify the precise DS_Nav revision for experiments with this derivative. Do not attribute inherited commit history, field results or algorithms to the downstream maintainers.

The root [Apache 2.0 license](LICENSE) is preserved. Third-party components retain their respective notices and terms. For DS_Nav issues, contact the [downstream project](https://github.com/zhefu-666/DS_Nav/issues).

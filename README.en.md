# BIT RoboMaster Sentry Navigation

[中文文档](README.md) · [Contributing](CONTRIBUTING.md) · [License](LICENSE)

This repository brings together the ROS 2 navigation software and simulation tools for the Beijing Institute of Technology RoboMaster sentry project. You can inspect the path from a LiDAR observation to a chassis command, or run a short rules-based match on a CPU without robot hardware.

## Run the headless demo

Use Python 3.10 on Linux. The explicit branch selects the current project even if your checkout would otherwise open the historical maps branch.

```bash
git clone --branch main --single-branch https://github.com/zhefu-666/ds_nav.git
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

- [Separating simulation from training](https://github.com/zhefu-666/ds_nav/commit/e0a40253576b42155a1d354dd521994270a9d5e0) preserved the old entry points and added regression coverage.
- [Correcting simulated projectile speed](https://github.com/zhefu-666/ds_nav/commit/69785f24866a17c67c1d1c470c139ee86e60fedb) aligned a rule across training, evaluation and matches.
- [Simulation integration notes](docs/simulation_integration/README.md) describe the ROS integration and its test boundaries.

If you reproduce a failure, include the revision, seed, command and a small sanitized output sample in an issue. Reports from other robot configurations are especially useful when they identify which calibration or timing assumptions changed.

The repository includes original integration work and third-party components. The root license is Apache 2.0. Preserve upstream notices and check the relevant module licenses before redistribution.

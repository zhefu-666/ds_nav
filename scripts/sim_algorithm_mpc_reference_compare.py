#!/usr/bin/env python3
"""Compare explicit-time MPC and the legacy nearest-point reference on fixed inputs."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/algorithm_framework/ds_navigation_executor'))

from contracts import Request, State, Trajectory, angle_error
from plugins import Mpc, Profile


def nearest_reference(samples, jerk, state, offsets, planner_period):
    """Reproduce the legacy opt_path sampler for poses already in one frame."""
    positions = samples[:, :2]
    delta = np.asarray(state[:2]) - positions
    nearest = int(np.argmin(np.sum(delta * delta, axis=1)))
    index = float(nearest)
    if nearest < len(samples) - 1:
        segment = positions[nearest + 1] - positions[nearest]
        length_sq = segment @ segment
        if length_sq > 1e-6:
            projection = segment @ delta[nearest] / length_sq
            if -.5 < projection < 1.:
                index += projection
    target_index = np.clip(max(0., index) + offsets / planner_period, 0, len(samples) - 1)
    result = []
    for value in target_index:
        lower = int(value)
        p = samples[lower]
        if lower == len(samples) - 1:
            result.append([p[0], p[1], p[6], 0., 0., 0.])
            continue
        alpha = value - lower
        dt = alpha * planner_period
        q = samples[lower + 1]
        xy = p[:2] + p[2:4] * dt + .5 * p[4:6] * dt**2 + jerk[lower] * dt**3 / 6.
        velocity = p[2:4] + p[4:6] * dt + .5 * jerk[lower] * dt**2
        result.append([*xy, p[6] + alpha * angle_error(q[6], p[6]), *velocity,
                       p[7] + alpha * (q[7] - p[7])])
    return np.array(result, dtype=np.float64)


def run(profile_path, library):
    profile = Profile(profile_path)
    controller = Mpc(profile, library)
    uniform = np.arange(41, dtype=np.float64) * .05
    mixed = np.concatenate(([0.], np.cumsum(np.tile([.03, .07], 20))))
    scenarios = (
        ('uniform_line', uniform, True, .85, .85, .12),
        ('delayed_tracking', uniform, True, .45, .95, .12),
        ('variable_period', mixed, True, .85, .85, .12),
        ('stationary_yaw', uniform, False, .85, .85, .0),
    )
    rows = []
    for label, times, translating, position_time, execution_time, speed in scenarios:
        samples = np.zeros((len(times), 8), dtype=np.float64)
        samples[:, 0] = speed * times
        samples[:, 2] = speed
        if not translating:
            samples[:, 6] = .2 * times
            samples[:, 7] = .2
        current = State(speed * position_time, 0., .2 * position_time if not translating else 0.,
                        0., 0., 0.)
        request = Request('compat_reference_check', label, 1, 1, 'synthetic_fixture',
                          current, tuple(samples[-1, [0, 1, 6]]), 1, 0.)
        trajectory = Trajectory(request, label, 1, 1, 3_000_000_001, times.copy(), samples)
        trajectory.validate()
        stamp = int(execution_time * 1e9) + 1
        timed = trajectory.reference(stamp, controller.offsets)
        nearest = nearest_reference(samples, np.zeros((len(times), 2)), current,
                                    controller.offsets, .05)
        legacy_command = np.empty(3)
        if not controller.native.command(np.array(current, dtype=np.float64), nearest, profile.speed,
                                         profile.yaw_speed, legacy_command):
            raise ValueError('MPC rejected the nearest-point reference')
        current_command = controller.compute(current, trajectory, stamp)
        position_delta = float(np.max(np.linalg.norm(timed[:, :2] - nearest[:, :2], axis=1)))
        yaw_delta = float(np.max(np.abs(timed[:, 2] - nearest[:, 2])))
        command_delta = float(np.max(np.abs(np.asarray(current_command) - legacy_command)))
        checks = {
            'uniform_line': abs(position_delta) < 1e-10 and abs(command_delta) < 1e-9,
            'delayed_tracking': position_delta > .04,
            'variable_period': position_delta > .001,
            'stationary_yaw': yaw_delta > .15,
        }
        rows.append(dict(name=label, passed=bool(checks[label]), max_reference_xy_difference_m=position_delta,
                         max_reference_yaw_difference_rad=yaw_delta,
                         max_command_difference=command_delta,
                         nearest_point_command=legacy_command.tolist(),
                         explicit_time_command=np.asarray(current_command).tolist()))
    sources = [profile_path, library, Path(__file__).resolve(),
               ROOT / 'src/navigation/minco_controller/src/minco_mpc_controller.cpp',
               ROOT / 'src/algorithm_framework/ds_navigation_executor/plugins.py',
               ROOT / 'src/algorithm_framework/ds_navigation_executor/contracts.py']
    return {'scope': 'reference_sampler_comparison_same_native_solver', 'passed': all(r['passed'] for r in rows),
            'cases': rows, 'sha256': {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in sources}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', required=True, type=Path)
    parser.add_argument('--library', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    result = run(args.profile.resolve(), args.library.resolve())
    with args.output.open('x') as output:
        json.dump(result, output, indent=2, allow_nan=False)
    print(f"Reference comparison passed={result['passed']} {args.output}")
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

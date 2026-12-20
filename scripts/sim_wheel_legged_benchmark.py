#!/usr/bin/env python3
"""Replay the controller, terminal logic and command gate against a planar plant."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from geometry_msgs.msg import Twist
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
FRAMEWORK = ROOT / 'src/algorithm_framework/ds_navigation_executor'
BRIDGE = ROOT / 'src/simulation_integration/huananhu_sim_bridge/scripts'
PROFILES = ROOT / 'config/algorithm_framework/profiles'
OUT = ROOT / 'artifacts/algorithm_framework_20261220'
sys.path[:0] = [str(FRAMEWORK), str(BRIDGE)]
from contracts import Request, State, Trajectory, angle_error
from executor import Navigation, Task
from plugins import Profile
from sim_command_gate import CommandGate


def gate_check():
    sink = SimpleNamespace(publish=lambda msg: None)
    gate = SimpleNamespace(mode='disabled', last=0., pub=sink, status=sink, upright=True,
                           valid=True, valid_at=0., healthy_at=dict(base=0., imu=0., joints=0.),
                           posture_ready=True, posture_at=0., contact_at=-10.)
    command = Twist()
    command.linear.x = .1
    observed = []
    with patch('sim_command_gate.time.monotonic') as clock:
        for index, (mode, source) in enumerate([('auto', 'auto'), ('manual', 'auto'),
                                                ('manual', 'manual'), ('estop', 'manual'),
                                                ('auto', 'manual'), ('auto', 'auto')], 1):
            clock.return_value = .05 * index
            CommandGate.on_mode(gate, String(data=mode))
            CommandGate.on_cmd(gate, command, source)
            CommandGate.tick(gate)
            observed.append(dict(mode=mode, source=source, vx=gate.output.linear.x))
    return dict(sequence=observed, passed=[row['vx'] > 0 for row in observed] ==
                [True, False, True, False, False, True])


def replay(profile, library, grid, case, limits, zone=None):
    initial, target = case['start'], tuple(case['target'])
    state = State(*initial, 0., 0., 0.)
    search, generator, tracker = [profile.plugin(role, profile, library)
                                  for role in ('search', 'trajectory', 'controller')]
    reserve = grid.planning_reserve()
    request = Request('benchmark', case['name'], 1, 1, grid.version, state, target, 0,
                      time.monotonic() + .08)
    route = None
    if reserve.contains(initial[:2]) and reserve.contains(target[:2]):
        route = search.plan(request, reserve)
    route = route or search.plan(request, grid)
    if not route:
        return dict(name=case['name'], passed=False, reason='no_path')
    times, samples = generator.generate(route, request, grid)
    trajectory = Trajectory(request, 'benchmark', 0, 0, round((times[-1]+5)*1e9), times, samples)
    trajectory.validate()
    task = Task(case['name'], target, math.inf, None, trajectory=trajectory)
    clock = SimpleNamespace(nanoseconds=0)
    result = {}
    node = SimpleNamespace(task=task, grid=grid, active_grid=grid, controller=tracker,
                           profile=profile, last_tick=None, clock_ns=0, live=None,
                           planner=SimpleNamespace(ready=True), was_ready=True,
                           get_clock=lambda: SimpleNamespace(now=lambda: clock),
                           healthy=lambda now: True, owns_graph=lambda: True,
                           state=lambda: (state, clock.nanoseconds), height_pub=True,
                           update_live_map=lambda: None, record=lambda *args, **kwargs: None,
                           publish_height=lambda: None, publish=lambda cmd=(0., 0., 0.):
                           setattr(node, 'cmd', cmd), finish=lambda status, reason:
                           result.update(status=status, reason=reason))
    errors, lateral, path_errors, tunnel_speeds, margins, heights = [], [], [], [], [], []
    trigger, contacts, overshoot = None, 0, 0.
    axis = np.subtract(target[:2], initial[:2])
    axis /= max(1e-9, np.linalg.norm(axis))
    for stamp in range(0, trajectory.expires_ns + 1_100_000_000, 50_000_000):
        clock.nanoseconds = stamp
        node.cmd = (0., 0., 0.)
        Navigation.control(node)
        forward, sideways, yaw_rate = node.cmd
        lateral.append(abs(sideways))
        reference = trajectory.reference(stamp, np.array([0.]))[0]
        errors.append(math.dist(state[:2], reference[:2]))
        path_errors.append(float(np.linalg.norm(samples[:, :2] - state[:2], axis=1).min()))
        overshoot = max(overshoot, float(np.dot(np.subtract(state[:2], target[:2]), axis)))
        heights.append(tracker.target_height)
        contacts += int(not grid.contains(state[:2]))
        if zone:
            distance = abs(state.x) - 3.5
            if trigger is None and tracker.height_goal < .38:
                trigger = distance
            if zone['x_min'] <= state.x <= zone['x_max']:
                tunnel_speeds.append(abs(forward))
                side = min(state.y - zone['y_min'], zone['y_max'] - state.y) - profile.clearance
                margins.append(min(.2495 - tracker.target_height, side))
                contacts += int(margins[-1] <= 0)
        if result:
            break
        heading = state.yaw + .025 * yaw_rate
        velocity = forward * math.cos(heading), forward * math.sin(heading)
        state = State(state.x + .05 * velocity[0], state.y + .05 * velocity[1],
                      state.yaw + .05 * yaw_rate, *velocity, yaw_rate)
    endpoint = math.dist(state[:2], target[:2])
    yaw_error = abs(math.degrees(angle_error(target[2], state.yaw)))
    passed = (result.get('status') == 'SUCCEEDED' and endpoint <= limits['ordinary_position_error_m']
              and yaw_error <= limits['ordinary_yaw_error_deg'] and max(lateral) == contacts == 0)
    if zone:
        result.update(trigger_m=trigger, min_margin_m=min(margins, default=None),
                      max_tunnel_speed=max(tunnel_speeds, default=None), final_height_m=heights[-1],
                      max_height_rate=float(max(abs(np.diff(heights))) / .05))
        passed = (passed and trigger is not None and .49-1e-8 <= trigger <= .50+1e-8
                  and bool(margins) and min(margins) > .001 and heights[-1] == .38
                  and max(tunnel_speeds) <= profile.speed * profile.robot_spec['crouch_speed_scale'] + 1e-9
                  and result['max_height_rate'] <= profile.robot_spec['height_rate_m_s'] + 1e-9)
    return dict(name=case['name'], passed=bool(passed), route=route, time_s=stamp/1e9,
                rmse_m=float(np.mean(np.square(errors))**.5), endpoint_m=endpoint,
                path_rmse_m=float(np.mean(np.square(path_errors))**.5), overshoot_m=overshoot,
                yaw_error_deg=yaw_error, max_abs_vy=max(lateral), envelope_contacts=contacts, **result)


def run(library):
    profile = Profile(PROFILES / 'f_wheel_legged_sim.yaml')
    grid = profile.grid()
    manifest = PROFILES / 'ordinary_navigation_cad_candidate.json'
    limits = json.loads(manifest.read_text())
    ordinary = [replay(profile, library, grid, case, limits)
                for _ in range(limits['required_repetitions']) for case in limits['cases']]
    tunnels = []
    for zone in profile.low_clearance_zones:
        center = (zone['y_min'] + zone['y_max']) / 2
        sign = 1 if zone['x_min'] < 0 else -1
        case = dict(name='west' if sign == 1 else 'east', start=[-4.1*sign, center, 0.],
                    target=[-.9*sign, center, 0.])
        tunnels.append(replay(profile, library, grid, case, limits, zone))
    gate = gate_check()
    files = [profile.path, manifest, profile.path.parent / profile.data['robot_spec'], library,
             library.with_name('libds_algorithm_sim_search.so'), BRIDGE / 'sim_command_gate.py',
             *[FRAMEWORK / name for name in ('wheel_legged.py', 'executor.py', 'plugins.py')]]
    hashes = {str(path.resolve().relative_to(ROOT) if path.resolve().is_relative_to(ROOT) else path):
              hashlib.sha256(path.read_bytes()).hexdigest() for path in files}
    metrics = {key: float(np.mean([row[key] for row in ordinary if key in row]))
               for key in ('rmse_m', 'path_rmse_m', 'endpoint_m', 'time_s', 'overshoot_m')}
    metrics['tunnel_time_s'] = sum(row.get('time_s', 0) for row in tunnels)
    return dict(sha256=hashes, grid_version=grid.version, ordinary=ordinary, tunnels=tunnels,
                gate=gate, means=metrics, passed=gate['passed'] and len(ordinary) == 30
                and all(row['passed'] for row in ordinary + tunnels))


def physics(directory):
    path = directory / 'match_report.json'
    report = json.loads(path.read_text())
    rows = report['telemetry']
    metrics = {}
    for name in report['profiles']:
        trace = [json.loads(line) for line in (directory / (name + '.jsonl')).read_text().splitlines()]
        terminal = {row['task']: row for row in trace if row['kind'] == 'terminal'}
        for plan in (row for row in trace if row['kind'] == 'trajectory_accepted'):
            start = plan['start_ns'] / 1e9
            end = terminal[plan['task']]['stamp_ns'] / 1e9
            measured = [row for row in rows if start <= row['time'] <= end and row['robots'][name]['pose']]
            offsets = np.array([row['time'] - start for row in measured])
            poses = np.array([row['robots'][name]['pose'][:2] for row in measured])
            reference = np.array(plan['reference_pva'])
            interpolated = np.column_stack([np.interp(offsets, plan['time_from_start'], reference[:, axis])
                                            for axis in (0, 1)])
            metrics[plan['task']] = dict(samples=len(measured), duration_s=end-start,
                                         rmse_m=float(np.mean(np.sum((poses-interpolated)**2, axis=1))**.5))
    return dict(result=report['result'], checks=report['checks'], evidence=str(path),
                sha256=hashlib.sha256(path.read_bytes()).hexdigest(), tracking=metrics,
                observations=[row for row in report['goals'] if {'arrivals', 'trigger_m', 'mode'} & row.keys()],
                body_contacts=rows[-1]['contacts'], max_abs_vy=max(abs(cmd[1]) for row in rows
                                                                  for cmd in row['commands'].values()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', type=Path, default=OUT / 'build_isolated/libds_algorithm_sim_native.so')
    parser.add_argument('--output', type=Path, default=OUT / 'wheel_legged_acceptance')
    parser.add_argument('--baseline', action='store_true')
    parser.add_argument('--gazebo', nargs=3, type=Path, metavar=('ORDINARY', 'TUNNELS', 'MODES'))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    baseline = args.output / 'before.json'
    current = run(args.library.resolve())
    print(current['means'], sum(row['passed'] for row in current['ordinary']), current['tunnels'])
    if args.baseline:
        with baseline.open('x') as stream:
            json.dump(current, stream, indent=2, allow_nan=False)
    else:
        before = json.loads(baseline.read_text())
        if before['grid_version'] != current['grid_version'] or any(
                before['sha256'].get(key) != value for key, value in current['sha256'].items()
                if Path(key).name not in ('plugins.py', 'wheel_legged.py', 'f_wheel_legged_sim.yaml')):
            raise ValueError('non-comparable baseline')
        report = dict(scope='Before/after: 20 Hz ideal kinematics, envelope tests and separate gate replay. '
                      'Gazebo: tuned only, truth odometry, 20 Hz sampled tracking, chassis contacts and joint-derived clearance.',
                      before=before, after=current, delta={key: value-before['means'][key]
                                                        for key, value in current['means'].items()})
        passed = current['passed'] and all(report['delta'][key] < 0 for key in
                                           ('rmse_m', 'endpoint_m', 'time_s', 'tunnel_time_s'))
        if args.gazebo:
            report['gazebo'] = {key: physics(directory) for key, directory in
                                zip(('ordinary', 'tunnels', 'modes'), args.gazebo)}
            passed = (passed and all(row['result'] == 'PASS' and row['max_abs_vy'] == 0.
                                     for row in report['gazebo'].values())
                      and len(report['gazebo']['ordinary']['tracking']) == 10
                      and len(report['gazebo']['tunnels']['tracking']) == 2
                      and report['gazebo']['modes']['checks']['estop'])
        report['result'] = 'PASS' if passed else 'NEEDS_FIX'
        (args.output / 'acceptance_summary.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        sys.exit(not passed)

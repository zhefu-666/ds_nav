#!/usr/bin/env python3
"""Independent scoring of framework development runs from recorded truth and gate output."""
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml

from sim_evidence_gate import check_stream, evaluate, shutdown_gate
from sim_trajectory_evaluate import chassis_to_base, yaw


def load_jsonl(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def physical_stop(truth, row, limits):
    after = row['terminal_ns'] + round(limits['settle_sim_s'] * 1e9)
    pose = [(item['stamp_ns'], chassis_to_base(item['pose']))
            for item in truth if after <= item['stamp_ns'] <= row['end_ns']]
    velocities, yaw_rates = [], []
    for (stamp_a, a), (stamp_b, b) in zip(pose, pose[1:]):
        dt = (stamp_b - stamp_a) / 1e9
        if not 0 < dt <= .15:
            return {'passed': False, 'reason': 'stop_truth_gap'}
        velocities.append(math.dist(a['position'][:2], b['position'][:2]) / dt)
        yaw_rates.append(abs(math.remainder(yaw(b['orientation']) - yaw(a['orientation']), math.tau)) / dt)
    observed = (pose[-1][0] - pose[0][0]) / 1e9 if pose else 0.
    return {
        'passed': bool(velocities and observed >= limits['observe_sim_s']
                       and max(velocities) <= limits['max_xy_speed_m_s']
                       and max(yaw_rates) <= limits['max_yaw_rate_rad_s']),
        'observed_sim_s': observed,
        'max_xy_speed_m_s': max(velocities, default=None),
        'max_yaw_rate_rad_s': max(yaw_rates, default=None),
    }


def prior_distances(directory):
    hashes = json.loads((directory / 'sha256.json').read_text())
    metadata = next(Path(name) for name in hashes if Path(name).name == 'rmul_2027.yaml')
    spec = yaml.safe_load(metadata.read_text())
    image_path = metadata.parent / spec['image']
    for path in (metadata, image_path):
        if hashlib.sha256(path.read_bytes()).hexdigest() != hashes.get(str(path)):
            raise ValueError(f'prior map evidence changed: {path}')
    with Image.open(image_path) as image:
        grayscale = np.array(image, dtype=np.float64)[::-1] / 255.
    occupancy = grayscale if spec['negate'] else 1. - grayscale
    free = occupancy < spec['free_thresh']
    distances = distance_transform_edt(np.pad(free, 1, constant_values=False))[1:-1, 1:-1]
    return np.asarray(spec['origin'][:2]), spec['resolution'], distances * spec['resolution']


def assess_crossing(row, events, trace, truth):
    spec = row['crossing']
    if not row.get('crossing_remove_ns'):
        return {'passed': False, 'reason': 'fixture_incomplete'}
    start, end = row['crossing_spawn_ns'], row['crossing_remove_request_ns']
    stream = check_stream(events, 'crossing_fixture_truth', start, end, 250_000_000)
    samples = [event for event in events if event['kind'] == 'crossing_fixture_truth'
               and start <= event['stamp_ns'] <= end]
    if not stream['passed']:
        return {'passed': False, 'truth_stream': stream}
    first, last = samples[0], samples[-1]
    dx = last['position'][0] - first['position'][0]
    speed = dx / ((last['stamp_ns'] - first['stamp_ns']) / 1e9)
    y_drift = max(abs(event['position'][1] - spec['pose'][1]) for event in samples)
    across = [event['stamp_ns'] for event in samples
              if abs(event['position'][0] - row['target'][0]) <= .45]
    if not across:
        return {'passed': False, 'reason': 'missing_pose_across_goal_line'}
    settled = [event for event in truth if across[0] <= event['stamp_ns'] <= across[-1]
               and abs(event['pose']['position'][1] - spec['pose'][1]) <= 1.2]
    holds = [event for event in trace if event['kind'] == 'hold' and event['task'] == row['task_id']
             and start <= event['stamp_ns'] < end]
    # Physical stop while the obstacle is near the goal line is required for
    # this development fixture. A mode message alone does not prove waiting.
    waited = False
    for hold in holds:
        stop_start = max(hold['stamp_ns'] + 1_000_000_000, across[0])
        window = [event for event in settled
                  if stop_start <= event['stamp_ns'] <= stop_start + 1_500_000_000]
        if len(window) >= 2 and window[-1]['stamp_ns'] - window[0]['stamp_ns'] >= 1_000_000_000:
            origin = window[0]['pose']['position'][:2]
            waited |= max(math.dist(origin, event['pose']['position'][:2]) for event in window) <= .05
    replanned = any(event['kind'] == 'trajectory_accepted' and event['task'] == row['task_id']
                    and event['stamp_ns'] > holds[-1]['stamp_ns'] for event in trace) if holds else False
    passed = (row['status'] == 'succeeded' and dx >= spec['distance_m'] - .12
              and abs(speed - spec['speed_m_s']) <= .025
              and y_drift <= .04 and waited and replanned and 'data: true' in row['crossing_spawn_ack']
              and 'data: true' in row['crossing_remove_ack'])
    return {'passed': passed, 'truth_stream': stream, 'travel_m': dx, 'speed_m_s': speed,
            'lateral_drift_m': y_drift, 'hold_count': len(holds), 'physically_waited': waited,
            'replanned': replanned}


def assess(directory):
    definitions = json.loads((directory / 'cases.json').read_text())
    trial = json.loads((directory / 'trial.json').read_text())
    clearance_map = prior_distances(directory) if definitions.get('required_repetitions') else None
    events = load_jsonl(directory / 'trajectory.jsonl')
    trace = load_jsonl(directory / 'framework.jsonl')
    truth = [event for event in events if event['kind'] == 'truth']
    commands = [event for event in events if event['kind'] == 'command']
    tasks = {event['task']: event for event in trace if event['kind'] == 'terminal'}
    trajectories = {event['task']: event for event in trace if event['kind'] == 'trajectory_accepted'}
    plans = [event for event in trace if event['kind'] == 'plan_result']
    intervals = [event['interval_s'] for event in trace if event['kind'] == 'tick']
    rows = []
    reasons = [trial['error']] if trial['error'] else []
    for row in trial['cases']:
        scored = {'name': row['name'], 'action_status': row.get('status'),
                  'passed': row.get('status') == row['expect'] and not row.get('result_wait_timed_out')}
        if row.get('result_wait_timed_out'):
            scored['result_wait_timed_out'] = True
        rows.append(scored)
        if row.get('status') == 'rejected' or row['expect'] == 'rejected':
            continue
        if (not row.get('task_id') or 'end_ns' not in row
                or not 0 < row['start_ns'] < row['end_ns']):
            scored.update(passed=False, evidence_error='missing_action_or_interval')
            continue
        gate = evaluate(events, row['start_ns'], row['end_ns'])
        stop = physical_stop(truth, row, definitions['physical_stop'])
        terminal = tasks.get(row['task_id'])
        after = [event for event in commands if terminal and
                 terminal['stamp_ns'] + 150_000_000 <= event['stamp_ns'] <= row['end_ns']]
        zero_tail = bool(after) and all(not any(abs(value) > 1e-9 for value in event['velocity'])
                                        for event in after)
        scored.update(evidence=gate, stop=stop, terminal=terminal, zero_tail=zero_tail)
        scored['passed'] &= gate['passed'] and stop['passed'] and zero_tail
        if row['expect'] == 'succeeded':
            trajectory = trajectories.get(row['task_id'])
            scanned = [event for event in truth
                       if trajectory and trajectory['start_ns'] <= event['stamp_ns'] <= row['terminal_ns']]
            if scanned and 'time_from_start' in trajectory:
                time = np.array([(event['stamp_ns'] - trajectory['start_ns']) / 1e9 for event in scanned])
                measured = np.array([chassis_to_base(event['pose'])['position'][:2] for event in scanned])
                reference = np.array(trajectory['reference_pva'])
                expected = np.column_stack([
                    np.interp(time, trajectory['time_from_start'], reference[:, axis]) for axis in range(2)])
                scored['tracking_rmse_m'] = float(np.sqrt(np.mean(np.sum((measured - expected)**2, axis=1))))
                scored['truth_path_length_m'] = float(np.linalg.norm(np.diff(measured, axis=0), axis=1).sum())
                if clearance_map:
                    origin, resolution, distances = clearance_map
                    x, y = np.floor((measured - origin) / resolution).astype(np.intp).T
                    if ((0 <= x) & (x < distances.shape[1]) &
                        (0 <= y) & (y < distances.shape[0])).all():
                        scored['minimum_prior_obstacle_distance_m'] = float(distances[y, x].min())
            if 'start' in row:
                initial = [event for event in truth
                           if abs(event['stamp_ns'] - row['start_ns']) <= 150_000_000]
                if initial:
                    sample = min(initial, key=lambda event: abs(event['stamp_ns'] - row['start_ns']))
                    position = chassis_to_base(sample['pose'])['position'][:2]
                    scored['xy_start_error_m'] = math.dist(position, row['start'][:2])
                    scored['passed'] &= scored['xy_start_error_m'] <= definitions['ordinary_position_error_m']
                else:
                    scored['passed'] = False
            near = [event for event in truth
                    if row['end_ns'] - 150_000_000 <= event['stamp_ns'] <= row['end_ns']]
            if near:
                target = row['target']
                pose = chassis_to_base(near[-1]['pose'])
                distance = math.dist(target[:2], pose['position'][:2])
                heading = abs(math.degrees(math.remainder(target[2] - yaw(pose['orientation']), math.tau)))
                scored.update(xy_error_m=distance, yaw_error_deg=heading)
                scored['passed'] &= (distance <= definitions['ordinary_position_error_m'] and
                                     heading <= definitions['ordinary_yaw_error_deg'])
            else:
                scored['passed'] = False
        if (obstacle := row.get('obstacle')) and 'release_ns' in row:
            holds = [event for event in trace if event['kind'] == 'hold' and event['task'] == row['task_id']]
            held = [event for event in truth if row['start_ns'] <= event['stamp_ns']
                    <= row['release_request_ns']]
            released_plans = [event for event in trace if event['kind'] == 'trajectory_accepted'
                              and event['task'] == row['task_id']
                              and event['stamp_ns'] >= row['release_request_ns']]
            displacement = None
            if held:
                positions = [event['pose']['position'][:2] for event in held]
                displacement = max(math.dist(positions[0], pose) for pose in positions)
            proven = (bool(held and released_plans) and 'data: true' in row['spawn_ack']
                      and 'data: true' in row['release_ack'] and not row['terminated_before_release']
                      and any(h['stamp_ns'] <= row['release_request_ns'] for h in holds)
                      and displacement is not None and displacement <= obstacle['max_hold_displacement_m'])
            scored.update(blocked_hold_events=holds, hold_displacement_m=displacement,
                          released_and_replanned=bool(released_plans))
            scored['passed'] &= proven
        elif obstacle:
            scored['passed'] = False
        if row.get('crossing'):
            scored['crossing'] = assess_crossing(row, events, trace, truth)
            scored['passed'] &= scored['crossing']['passed']
        fault = row.get('fault')
        if row['expect'] == 'canceled' or fault:
            request_ns = row.get('cancel_request_ns', 0)
            recent_truth = [event for event in truth
                            if request_ns - 250_000_000 <= event['stamp_ns'] <= request_ns]
            moving = False
            if len(recent_truth) > 1:
                first, last = recent_truth[0], recent_truth[-1]
                dt = (last['stamp_ns'] - first['stamp_ns']) / 1e9
                if dt >= .15:
                    speed = math.dist(first['pose']['position'][:2],
                                      last['pose']['position'][:2]) / dt
                    scored['pre_cancel_truth_speed_m_s'] = speed
                    moving = speed >= .03
            scored['passed'] &= moving
            if fault == 'clock_pause':
                elapsed = row.get('pause_end_wall_s', 0) - row.get('pause_start_wall_s', 0)
                clock_advance = row.get('pause_end_ns', 0) - row.get('pause_start_ns', 0)
                stopped_during_pause = bool(terminal and
                    row.get('pause_start_wall_s', math.inf) <= terminal['wall_s']
                    <= row.get('pause_end_wall_s', 0))
                scored.update(pause_wall_s=elapsed, pause_clock_advanced_ns=clock_advance,
                              revoked_during_pause=stopped_during_pause)
                scored['passed'] &= bool(.8 <= elapsed < 2.0 and 0 <= clock_advance <= 100_000_000
                    and row.get('terminal_during_pause') and stopped_during_pause
                    and terminal['reason'] in ('unhealthy_control_input', 'gate_invalid', 'localization_invalid')
                    and 'data: true' in row.get('pause_ack', '') and 'data: true' in row.get('resume_ack', ''))
            elif fault == 'planner_timeout':
                failures = [event for event in trace if event['kind'] == 'replacement_failed'
                            and event['task'] == row['task_id']]
                first = failures[0] if failures else None
                target_cutoff = first['deadline_wall_s'] if first else None
                actual_grace = terminal['wall_s'] - first['wall_s'] if first and terminal else None
                progress = bool(first and terminal and any(
                    first['stamp_ns'] <= event['stamp_ns'] < terminal['stamp_ns']
                    and math.hypot(*event['velocity'][:2]) > .01 for event in commands))
                scored.update(grace_wall_s=actual_grace, cutoff_wall_s=target_cutoff,
                              previous_trajectory_moved_in_grace=progress)
                scored['passed'] &= bool(first and terminal and row.get('refresh_ack')
                    and row.get('fault_process') and first['reason'] == 'TIMEOUT'
                    and terminal['reason'] == 'replacement_grace_expired'
                    and 0 < actual_grace <= .2 and terminal['wall_s'] <= target_cutoff and progress)
            elif fault:
                scored['passed'] &= (fault == 'pointlio_exit' and bool(row.get('fault_process'))
                                     and bool(terminal and terminal['reason'] in (
                                         'localization_invalid', 'gate_invalid', 'unhealthy_control_input')))
            else:
                scored['passed'] &= row.get('cancel_accepted') is True and bool(
                    terminal and terminal['reason'] == 'cancel_requested')
            scored['passed'] &= math.hypot(*row.get('pre_cancel_command', (0., 0.))[:2]) >= .11
            if terminal and 'cancel_request_wall_s' in row:
                event = 'fault' if fault else 'cancel'
                scored[f'{event}_to_terminal_wall_s'] = terminal['wall_s'] - row['cancel_request_wall_s']
                first_zero = next((event for event in commands
                                   if event['stamp_ns'] >= request_ns
                                   and not any(abs(v) > 1e-9 for v in event['velocity'])), None)
                if first_zero:
                    scored[f'{event}_to_actuator_zero_wall_s'] = (
                        first_zero['receipt_wall_monotonic_s'] - row['cancel_request_wall_s'])
    if len(rows) != len(definitions['cases']) or any(not item['passed'] for item in rows):
        reasons.append('development_cases_failed_or_missing')
    projection = trial.get('rog_map_projection')
    if projection is not None and (projection['invalid'] or projection['samples'] < 2
            or projection['latest_ns'] <= projection.get('first_verified_ns', 0)):
        reasons.append('missing_or_invalid_rog_map_projection')
    simulation_log = (directory / 'simulation.log').read_text(errors='replace')
    reasons.extend(shutdown_gate(json.loads((directory / 'shutdown.json').read_text()), simulation_log))
    if not plans or any(event['status'] == 'SUCCESS' and event['total_wall_s'] > .08 for event in plans):
        reasons.append('missing_plan_evidence_or_budget_violation')
    quantiles = statistics.quantiles(intervals, n=100) if len(intervals) > 1 else []
    return {
        'passed': not reasons,
        'admission': 'NOT_ADMITTED_DEVELOPMENT_ONLY',
        'cases': rows,
        'rog_map_projection': projection,
        'plans': plans,
        'tick_wall_s': {'count': len(intervals), 'p50': quantiles[49] if quantiles else None,
                        'p95': quantiles[94] if quantiles else None, 'p99': quantiles[98] if quantiles else None,
                        'max': max(intervals, default=None), 'miss_75ms': sum(v > .075 for v in intervals)},
        'reasons': reasons,
    }


def main():
    directory = Path(sys.argv[1])
    result = assess(directory)
    with (directory / 'assessment.json').open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

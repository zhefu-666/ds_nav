#!/usr/bin/env python3
"""Verify recorded trajectory generation offline without a command publisher."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FRAMEWORK = ROOT / 'src/algorithm_framework/ds_navigation_executor'
sys.path.insert(0, str(FRAMEWORK))

from contracts import State
from executor import IsolatedPlanner
from plugins import Profile
from sim_algorithm_assess import load_jsonl


def manifest_matches(manifest):
    return [name for name, digest in manifest.items()
            if not Path(name).is_file() or hashlib.sha256(Path(name).read_bytes()).hexdigest() != digest]


def verify(directory, profile_path, library):
    directory, profile_path, library = (path.resolve(strict=True) for path in
                                        (directory, profile_path, library))
    if not (directory / 'run.json').is_file() or not (directory / 'shutdown.json').is_file():
        return {'passed': False, 'reason': 'run_has_no_shutdown_evidence'}
    manifest = json.loads((directory / 'sha256.json').read_text())
    mismatches = manifest_matches(manifest)
    if not manifest or str(profile_path) not in manifest or str(library) not in manifest or mismatches:
        return {'passed': False, 'reason': 'recorded_version_does_not_match', 'mismatches': mismatches}
    trace = load_jsonl(directory / 'framework.jsonl')
    configuration = next(row for row in trace if row['kind'] == 'profile')
    goals = {row['task']: row for row in trace if row['kind'] == 'accepted'}
    measurements = {row['request']: row for row in trace if row['kind'] == 'plan_submitted'}
    trajectories = [row for row in trace if row['kind'] == 'trajectory_accepted']
    if not trajectories:
        return {'passed': False, 'reason': 'missing_recorded_trajectories'}

    profile = Profile(profile_path)
    grid = profile.grid()
    masks = {}
    live = configuration['live_projection']
    if live:
        for row in trace:
            if row['kind'] != 'map_update' or 'safe_mask_base64' not in row:
                continue
            packed = row['safe_mask_base64']
            if row['revision'] in masks and masks[row['revision']] != packed:
                return {'passed': False, 'reason': 'conflicting_masks_for_one_map_revision'}
            masks[row['revision']] = packed
        if not masks:
            return {'passed': False, 'reason': 'live_map_replay_requires_recorded_overlay'}
    planner = IsolatedPlanner(profile, library, grid.version, grid.safe.size if live else 0)
    results = []
    try:
        for recorded in trajectories:
            limit = time.monotonic() + 8.
            while not planner.ready and time.monotonic() < limit:
                planner.poll(time.monotonic())
                time.sleep(.003)
            if not planner.ready:
                results.append({'trajectory': recorded['trajectory'], 'passed': False,
                                'reason': 'worker_unavailable'})
                break
            goal = goals[recorded['task']]
            request_id = int(recorded['trajectory'].rsplit('-', maxsplit=1)[1])
            measured = measurements[request_id]
            if recorded['map_version'] != grid.version or measured['epoch'] != recorded['epoch']:
                results.append({'trajectory': recorded['trajectory'], 'passed': False,
                                'reason': 'recorded_map_or_epoch_mismatch'})
                continue
            overlay = None
            if live:
                revision = measured.get('map_revision')
                try:
                    packed = base64.b64decode(masks[revision], validate=True)
                    if len(packed) != (grid.safe.size + 7) // 8:
                        raise ValueError('incorrect packed map size')
                    mask = np.unpackbits(np.frombuffer(packed, dtype=np.uint8),
                                         count=grid.safe.size).astype(bool).reshape(grid.safe.shape)
                    if hashlib.sha256(mask.tobytes()).hexdigest() != revision:
                        raise ValueError('map revision digest mismatch')
                    overlay = SimpleNamespace(safe=mask, revision=revision)
                except (KeyError, ValueError) as exc:
                    results.append({'trajectory': recorded['trajectory'], 'passed': False,
                                    'reason': 'missing_or_invalid_recorded_mask', 'detail': str(exc)})
                    continue
            task = SimpleNamespace(identifier=goal['task'], target=tuple(goal['target']))
            request = planner.submit('offline_replay', task, recorded['epoch'],
                                     State(*measured['measured_state']), measured['measurement_ns'],
                                     time.monotonic(), overlay)
            response = None
            while response is None and time.monotonic() <= request.deadline + .1:
                response = planner.poll(time.monotonic())
                time.sleep(.001)
            result = {'trajectory': recorded['trajectory'], 'passed': False}
            if response is None or response[1] != 'SUCCESS':
                result['reason'] = response[1] if response else 'missing_worker_result'
            else:
                times, samples, *metadata = response[3]
                used_reserve = bool(metadata and metadata[0])
                old_times = np.array(recorded['time_from_start'])
                old_samples = np.array(recorded['reference_pva'])
                if times.shape == old_times.shape and samples.shape == old_samples.shape:
                    time_error = float(np.max(np.abs(times - old_times)))
                    sample_error = float(np.max(np.abs(samples - old_samples)))
                    result.update(max_time_error_s=time_error, max_sample_error=sample_error,
                                  passed=time_error <= 1e-9 and sample_error <= 1e-8
                                  and used_reserve == recorded.get('planning_reserve_used', False))
                else:
                    result['reason'] = 'trajectory_sample_shape_changed'
            results.append(result)
    finally:
        planner.close()
    return {'passed': len(results) == len(trajectories) and all(r['passed'] for r in results),
            'scope': 'live_overlay_trajectory_generation' if live else 'static_trajectory_generation',
            'trajectories': results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--library', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = verify(args.run, args.profile, args.library)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(f"Trajectory replay passed={result['passed']} {args.output}")
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

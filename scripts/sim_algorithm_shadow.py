#!/usr/bin/env python3
"""Generate candidate trajectories for the same frozen inputs without ROS actuation."""
import argparse
from contextlib import ExitStack
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
FRAMEWORK = ROOT / 'src/algorithm_framework/ds_navigation_executor'
PROFILES = ROOT / 'config/algorithm_framework/profiles'
sys.path.insert(0, str(FRAMEWORK))

from contracts import State, Trajectory
from executor import IsolatedPlanner
from plugins import Profile


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(worker):
    deadline = time.monotonic() + 10.
    while not worker.ready and time.monotonic() < deadline:
        worker.poll(time.monotonic())
        time.sleep(.002)
    if not worker.ready:
        raise TimeoutError('planner did not load the frozen grid')


def run(args):
    data = json.loads(args.cases.read_text())
    if not data['cases'] or data['schema_version'] != 1:
        raise ValueError('invalid frozen scenario')
    cases = [(row['name'], tuple(row['start']), tuple(row['target'])) for row in data['cases']]
    if any(len(start) != 3 or len(goal) != 3 or not all(map(math.isfinite, (*start, *goal)))
           for _, start, goal in cases):
        raise ValueError('each case must have finite three-dimensional start and goal poses')
    if len({name for name, _, _ in cases}) != len(cases):
        raise ValueError('duplicate case identifiers')
    profiles = {name: Profile(PROFILES / f'{name.lower()}_static_sim.yaml') for name in args.groups}
    versions = {profile.grid().version for profile in profiles.values()}
    if len(versions) != 1:
        raise ValueError('shadow profiles must use the same map geometry and motion guard')
    version = next(iter(versions))
    rows = []
    with ExitStack() as stack:
        workers = {}
        for key, profile in profiles.items():
            worker = IsolatedPlanner(profile, args.library.resolve(), version)
            stack.callback(worker.close)
            workers[key] = worker
        for epoch, (name, start, goal) in enumerate(cases, start=1):
            for worker in workers.values():
                prepare(worker)
            task = SimpleNamespace(identifier=name, target=goal)
            pending = dict(workers)
            for worker in pending.values():
                worker.submit('static_shadow', task, epoch, State(*start, 0., 0., 0.), 1,
                              time.monotonic())
            replies = {}
            while pending:
                for key, worker in tuple(pending.items()):
                    reply = worker.poll(time.monotonic())
                    if reply is not None:
                        replies[key] = reply
                        del pending[key]
                if pending:
                    time.sleep(.001)
            candidates = {}
            for key in workers:
                request, status, _, payload = replies[key]
                candidate = {'status': status}
                if status == 'SUCCESS':
                    times, samples, *metadata = payload
                    trajectory = Trajectory(request, f'{key}:{name}', 1, 1,
                                            1 + round(times[-1] * 1e9), times, samples)
                    trajectory.validate()
                    candidate.update(time_from_start=times.tolist(), reference_pva=samples.tolist(),
                                     planning_reserve_used=bool(metadata and metadata[0]))
                candidates[key] = candidate
            rows.append(dict(case=name, start=start, goal=goal, candidates=candidates))
    native_search = args.library.with_name('libds_algorithm_sim_search.so')
    files = [args.cases, args.library, *[profile.path for profile in profiles.values()],
             *sorted(FRAMEWORK.glob('*.py'))]
    if native_search.is_file():
        files.append(native_search)
    return {'scope': 'offline_shadow_static', 'map_version': version,
            'ros_initialized': False, 'timing_comparison': False,
            'passed': all(output['status'] == 'SUCCESS' for row in rows
                          for output in row['candidates'].values()),
            'sha256': {str(path.resolve()): digest(path) for path in files}, 'cases': rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=True, type=Path)
    parser.add_argument('--cases', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--groups', nargs='+', choices=tuple('ABCDE'), default=list('ABCDE'))
    args = parser.parse_args()
    if len(set(args.groups)) != len(args.groups) or args.output.exists():
        parser.error('groups must be distinct and output must be new')
    result = run(args)
    with args.output.open('x') as file:
        json.dump(result, file, indent=2, allow_nan=False)
    print(f"Offline shadow passed={result['passed']} {args.output}")
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

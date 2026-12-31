#!/usr/bin/env python3
"""Run and aggregate three fixed H05 rounds per selected profile, serially."""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

from sim_algorithm_ordinary_matrix import summarize


ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / 'config/algorithm_framework/profiles'


def write_json(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, indent=2, allow_nan=False)


def execute(args):
    stop = None

    def interrupt(signum, _frame):
        nonlocal stop
        stop = signal.Signals(signum)

    for dispatcher in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(dispatcher, interrupt)
    output = args.output.resolve()
    output.mkdir(parents=True)
    report = {'scope': 'H05_selected_profiles', 'profiles': {}, 'attempts': [], 'stop_reason': None}
    results = report['profiles']
    for group in args.groups:
        if stop is not None or report['stop_reason']:
            break
        config = PROFILES / f'{group.lower()}_static_sim.yaml'
        paths = []
        for index in range(1, 4):
            if stop is not None:
                break
            path = output / f'{group.lower()}_{index:02d}'
            command = [sys.executable, str(ROOT / 'scripts/sim_algorithm_run.py'),
                       '--domain', str(args.domain), '--library', str(args.library.resolve()),
                       '--cases', str(args.cases.resolve()), '--profile', str(config),
                       '--output', str(path)]
            if args.record_bag:
                command.append('--record-bag')
            runner = subprocess.Popen(command, cwd=ROOT)
            notified = False
            while runner.poll() is None:
                if stop is not None and not notified:
                    runner.send_signal(signal.SIGINT)
                    notified = True
                time.sleep(.1)
            paths.append(path)
            report['attempts'].append({'profile': group, 'run': str(path),
                                       'exit_code': runner.returncode})
            try:
                data = json.loads((path / 'run.json').read_text())
                exit_data = json.loads((path / 'shutdown.json').read_text())
                if (data['remaining_groups'] or data['escalations']
                        or not exit_data['shutdown_clean'] or exit_data['remaining']):
                    raise ValueError('owned processes did not shut down cleanly')
            except (OSError, KeyError, TypeError, ValueError) as exc:
                report['stop_reason'] = f'{path.name}: {exc}'
                break
        results[group] = summarize(args.cases.resolve(), config, paths)
        write_json(output / f'{group.lower()}_assessment.json', results[group])
    if stop is not None:
        report['stop_reason'] = stop.name
    report['passed'] = (not report['stop_reason'] and len(results) == len(args.groups)
                        and all(result['passed'] for result in results.values()))
    write_json(output / 'summary.json', report)
    return 0 if report['passed'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--cases', type=Path, default=PROFILES / 'ordinary_navigation_cad_candidate.json')
    parser.add_argument('--groups', nargs='+', choices=tuple('ABCDE'), default=list('ABCDE'))
    parser.add_argument('--domain', type=int, choices=(218, 219, 220, 221), default=218)
    parser.add_argument('--record-bag', action='store_true')
    args = parser.parse_args()
    if len(set(args.groups)) != len(args.groups):
        parser.error('groups must be distinct')
    if args.output.exists():
        parser.error('output directory already exists')
    return execute(args)


if __name__ == '__main__':
    raise SystemExit(main())

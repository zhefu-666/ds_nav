#!/usr/bin/env python3
"""Aggregate complete H05 ordinary-navigation runs from one frozen profile."""
import argparse
import hashlib
import json
from pathlib import Path


def read_json(path):
    return json.loads(path.read_text())


def comparable_commands(report):
    commands = report['commands']
    # The output sidecar is the single run-specific argument of this command.
    simulator = list(commands['simulation'])
    simulator[simulator.index('--shutdown-report') + 1] = '<run>/shutdown.json'
    return simulator, 'map_host' in commands, '--live-projection' in commands['framework']


def summarize(definition_path, profile_path, runs):
    definition, profile = definition_path.read_bytes(), profile_path.read_bytes()
    expected = read_json(definition_path)
    names = [case['name'] for case in expected['cases']]
    repetitions = expected['required_repetitions']
    if len(names) != 10 or len(set(names)) != len(names) or repetitions != 3:
        raise ValueError('H05 requires ten distinct routes with three repetitions')
    identity = {
        str(definition_path): hashlib.sha256(definition).hexdigest(),
        str(profile_path): hashlib.sha256(profile).hexdigest(),
    }
    reasons = []
    if len(runs) != repetitions:
        reasons.append('required_repetitions_not_met')
    rows = []
    seen_partitions = set()
    first_run = None
    for run in runs:
        row = {'run': str(run), 'passed_routes': [], 'issues': []}
        rows.append(row)
        try:
            manifest = read_json(run / 'sha256.json')
            report = read_json(run / 'run.json')
            score = read_json(run / 'assessment.json')
            trial = read_json(run / 'trial.json')
            if ((run / 'cases.json').read_bytes() != definition
                    or (run / 'profile.yaml').read_bytes() != profile
                    or any(manifest.get(path) != value for path, value in identity.items())):
                row['issues'].append('frozen_profile_or_cases_mismatch')
            command = comparable_commands(report)
            provenance = manifest, command
            if first_run is None:
                first_run = provenance
            elif first_run != provenance:
                row['issues'].append('run_provenance_changed')
            partition = report['partition']
            if (not partition.startswith('ds_algorithm_') or partition in seen_partitions
                    or report['error'] or report['escalations'] or report['remaining_groups']):
                row['issues'].append('isolated_clean_run_not_proven')
            seen_partitions.add(partition)
            if ([item['name'] for item in score['cases']] != names
                    or [item['name'] for item in trial['cases']] != names):
                row['issues'].append('missing_or_reordered_cases')
            row['passed_routes'] = [
                case['name'] for case, observed, goal in zip(score['cases'], trial['cases'], expected['cases'])
                if (case['name'] == observed['name'] == goal['name'] and case['passed'] is True
                    and case.get('evidence', {}).get('passed') is True
                    and case.get('stop', {}).get('passed') is True
                    and observed.get('target') == goal['target'] and observed.get('start') == goal['start'])]
            if not score['passed'] or len(row['passed_routes']) != len(names):
                row['issues'].append('case_or_run_failed')
        except (OSError, ValueError, KeyError, TypeError) as exc:
            row['issues'].append(f'invalid_run_evidence: {exc}')
    return {'scope': 'H05_ordinary_navigation_one_profile',
            'profile': str(profile_path), 'expected_routes': repetitions * len(names),
            'passed_routes': sum(len(row['passed_routes']) for row in rows),
            'passed': not reasons and not any(row['issues'] for row in rows),
            'reasons': reasons, 'runs': rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', type=Path, required=True)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    runs = [path.resolve() for path in args.runs]
    if len(set(runs)) != len(runs):
        parser.error('run directories must be distinct')
    score = summarize(args.cases.resolve(), args.profile.resolve(), runs)
    with args.output.open('x') as stream:
        json.dump(score, stream, indent=2)
    print(f"H05 passed={score['passed']} {score['passed_routes']}/{score['expected_routes']} {args.output}")
    return 0 if score['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

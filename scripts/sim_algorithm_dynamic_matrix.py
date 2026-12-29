#!/usr/bin/env python3
"""Aggregate H08 crossing and blocked-release trials from one frozen profile."""
import argparse
import hashlib
import json
from pathlib import Path

from sim_algorithm_ordinary_matrix import comparable_commands, read_json


def summarize(profile, fixtures, paths):
    profile_bytes = profile.read_bytes()
    fixture_bytes = {name: path.read_bytes() for name, path in fixtures.items()}
    fixture_specs = {name: json.loads(data)['cases'] for name, data in fixture_bytes.items()}
    profile_digest = hashlib.sha256(profile_bytes).hexdigest()
    seen_partitions = set()
    counts = dict.fromkeys(fixtures, 0)
    first_provenance = None
    rows = []
    for run in paths:
        row = {'run': str(run), 'fixture': None, 'passed': False, 'issues': []}
        rows.append(row)
        try:
            cases = (run / 'cases.json').read_bytes()
            match = next((key for key, data in fixture_bytes.items() if data == cases), None)
            row['fixture'] = match
            if match is None:
                row['issues'].append('unrecognized_case_fixture')
                continue
            manifest = read_json(run / 'sha256.json')
            report = read_json(run / 'run.json')
            score = read_json(run / 'assessment.json')
            trial = read_json(run / 'trial.json')
            fixture_path = str(fixtures[match])
            if (manifest.get(str(profile)) != profile_digest or (run / 'profile.yaml').read_bytes() != profile_bytes
                    or manifest.get(fixture_path) != hashlib.sha256(cases).hexdigest()):
                row['issues'].append('frozen_profile_or_cases_mismatch')
            map_params = manifest.get(str(run / 'rog_map.yaml'))
            map_host = report['commands']['map_host'][-4]
            bag = score.get('rosbag', {})
            if (not map_params or not manifest.get(map_host) or 'bag' not in report['commands']
                    or bag.get('missing_or_empty') != []
                    or not bag.get('storage_files_present') or not comparable_commands(report)[2]):
                row['issues'].append('live_mapping_or_bag_evidence_missing')
            common = {key: value for key, value in manifest.items()
                      if key not in (fixture_path, str(run / 'rog_map.yaml'))}
            provenance = (common, map_params, comparable_commands(report),
                          '--predict-motion' in report['commands']['framework'],
                          report.get('crossing_step_2ms', False))
            if first_provenance is None:
                first_provenance = provenance
            elif first_provenance != provenance:
                row['issues'].append('run_provenance_changed')
            partition = report['partition']
            if (report['domain'] not in (218, 219, 220, 221) or not partition.startswith('ds_algorithm_')
                    or partition in seen_partitions or report['error'] or report['escalations']
                    or report['remaining_groups']):
                row['issues'].append('isolated_clean_run_not_proven')
            if report['trial_returncode'] != 0:
                row['issues'].append('trial_nonzero_exit')
            seen_partitions.add(partition)
            required = fixture_specs[match]
            scored, observed = score['cases'], trial['cases']
            if (not score['passed'] or len(required) != 1 or len(scored) != 1 or len(observed) != 1
                    or scored[0]['name'] != required[0]['name'] or observed[0]['target'] != required[0]['target']
                    or not scored[0]['passed'] or not scored[0]['evidence']['passed'] or not scored[0]['stop']['passed']
                    or (match == 'crossing' and not scored[0]['crossing']['passed'])
                    or (match == 'blocked_release' and not scored[0]['released_and_replanned'])):
                row['issues'].append('dynamic_navigation_and_independent_score_failed')
        except (OSError, TypeError, ValueError, KeyError, IndexError) as exc:
            row['issues'].append(f'invalid_run_evidence: {exc}')
        row['passed'] = not row['issues']
        if row['passed']:
            counts[match] += 1
    return {'scope': 'H08_dynamic_navigation_one_profile', 'profile': str(profile),
            'passed': len(rows) == 10 and all(count == 5 for count in counts.values()),
            'expected_runs': 10, 'passed_by_fixture': counts, 'runs': rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--crossing', type=Path, required=True)
    parser.add_argument('--blocked-release', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('runs', nargs='+', type=Path)
    args = parser.parse_args()
    paths = [path.resolve() for path in args.runs]
    if len(set(paths)) != len(paths):
        parser.error('run directories must be distinct')
    fixtures = {'crossing': args.crossing.resolve(), 'blocked_release': args.blocked_release.resolve()}
    if fixtures['crossing'] == fixtures['blocked_release']:
        parser.error('crossing and blocked release must use distinct fixtures')
    score = summarize(args.profile.resolve(), fixtures, paths)
    with args.output.open('x') as output:
        json.dump(score, output, indent=2, allow_nan=False)
    print(f"H08 passed={score['passed']} {score['passed_by_fixture']} {args.output}")
    return 0 if score['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

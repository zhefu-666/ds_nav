#!/usr/bin/env python3
"""Score H06 repetitions from independently completed full tunnel missions."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path


STAGES = ('approach', 'entrance', 'passage', 'departure', 'relocalization',
          'navigation_refresh', 'goal')


def load(path):
    return json.loads(path.read_text())


def option(command, name, length=1):
    if name not in command:
        return None
    start = command.index(name) + 1
    values = command[start:start + length]
    if len(values) != length:
        raise ValueError(f'command missing value for {name}')
    return values[0] if length == 1 else values


def match_setting(command, name, expected):
    if expected is None:
        return name not in command
    actual = option(command, name)
    if actual is None:
        return False
    return (json.loads(actual) if isinstance(expected, list) else float(actual)) == expected


def summarize(scenario_path, profile_path, paths):
    scenario = load(scenario_path)
    runs_needed = scenario['runs_per_direction']
    directions = scenario['directions']
    if runs_needed != 5 or set(directions) != {'west_to_east', 'east_to_west'}:
        raise ValueError('H06 requires five full missions in each direction')
    center = scenario['center_x_m']
    profile = profile_path.read_bytes()
    digest = hashlib.sha256(profile).hexdigest()
    runs, counts, completed_missions, seen_partitions = [], Counter(), Counter(), set()
    reference_manifest = None
    for path in paths:
        row = {'run': str(path), 'direction': None, 'passages': [], 'passed': False, 'issues': []}
        runs.append(row)
        issues = row['issues']
        try:
            report = load(path / 'run.json')
            manifest = load(path / 'sha256.json')
            mission = load(path / 'mission/result.json')
            passage = load(path / 'mission/passage.json')
            score = load(path / 'assessment.json')
            if (manifest.get(str(profile_path)) != digest or (path / 'profile.yaml').read_bytes() != profile
                    or not any(Path(name).name == 'sim_tunnel_passage.py' for name in manifest)):
                issues.append('frozen_profile_or_tunnel_manifest_missing')
            if reference_manifest is None:
                reference_manifest = manifest
            elif manifest != reference_manifest:
                issues.append('run_provenance_changed')
            partition = report['partition']
            if (report['domain'] not in (218, 219, 220, 221) or not partition.startswith('ds_algorithm_')
                    or partition in seen_partitions or report['error'] or report['escalations']
                    or report['remaining_groups'] or report['trial_returncode'] != 0):
                issues.append('isolated_clean_full_mission_not_proven')
            seen_partitions.add(partition)
            start_x, goal_x = mission['start'][0], mission['goal'][0]
            direction = 'west_to_east' if start_x < center < goal_x else (
                'east_to_west' if goal_x < center < start_x else None)
            row['direction'] = direction
            expected = directions.get(direction)
            simulator, trial = (report['commands'][key] for key in ('simulation', 'trial'))
            expected_passes = int(option(trial, '--passes') or 1)
            if (expected is None or mission['goal'] != expected['goal']
                    or mission['route']['tunnel'] != scenario['tunnel']
                    or option(trial, '--tunnel') != scenario['tunnel']
                    or list(map(float, option(trial, '--goal', 3))) != expected['goal']
                    or not match_setting(simulator, '--spawn-pose', expected['spawn'])
                    or not match_setting(simulator, '--initial-imu-pose', expected['initial_imu_pose'])
                    or not match_setting(simulator, '--real-time-factor', scenario['real_time_factor'])
                    or not match_setting(simulator, '--wheel-proportional-gain',
                                         scenario['wheel_proportional_gain'])):
                issues.append('frozen_tunnel_fixture_mismatch')
            if ([stage['stage'] for stage in mission['stages']] != list(STAGES)
                    or mission['backend'] != 'algorithm_static'
                    or not mission['completed'] or not mission['disabled_confirmed']
                    or mission['truth_used_for_control'] is not False or mission.get('failure')
                    or not passage['completed'] or not passage['disabled_confirmed']
                    or expected_passes not in (1, 3, 5, 7, 9)
                    or len(passage['passes']) != expected_passes):
                issues.append('required_mission_stages_not_proven')
            else:
                previous_x = start_x
                for passage_result in passage['passes']:
                    actual_x = passage_result['target'][0]
                    if abs(abs(actual_x - center) - 1.7) > 1e-6 or (actual_x - center) * (previous_x - center) >= 0:
                        issues.append('traversal_did_not_reach_opposite_staging_point')
                        break
                    row['passages'].append('west_to_east' if actual_x > center else 'east_to_west')
                    previous_x = actual_x
            if (not score['passed'] or score['reasons'] or not score['cad_scored_samples']
                    or score['cad_rejected_samples'] or score['minimum_roof_margin_m'] <= 0
                    or score['minimum_side_margin_m'] < .002
                    or len(score['endpoints']) != 4 + expected_passes
                    or not all(endpoint['passed'] is True for endpoint in score['endpoints'])):
                issues.append('independent_mission_score_failed')
        except (AttributeError, OSError, ValueError, TypeError, KeyError, IndexError) as exc:
            issues.append(f'invalid_run_evidence: {exc}')
        row['passed'] = not issues
        if row['passed']:
            counts.update(row['passages'])
            completed_missions[row['direction']] += 1
    passed = (all(row['passed'] for row in runs)
              and all(counts[direction] == runs_needed and completed_missions[direction] for direction in directions))
    return {'scope': 'H06_complete_missions_and_directional_passages_one_profile', 'passed': passed,
            'profile': str(profile_path), 'scenario_sha256': hashlib.sha256(scenario_path.read_bytes()).hexdigest(),
            'expected_passes': 2 * runs_needed, 'passed_by_direction': {key: counts[key] for key in directions},
            'completed_missions_by_start_direction': {key: completed_missions[key] for key in directions},
            'runs': runs}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', required=True, type=Path)
    parser.add_argument('--profile', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('runs', nargs='+', type=Path)
    args = parser.parse_args()
    runs = [path.resolve() for path in args.runs]
    if len(set(runs)) != len(runs):
        parser.error('run directories must be distinct')
    result = summarize(args.scenario.resolve(), args.profile.resolve(), runs)
    with args.output.open('x') as output:
        json.dump(result, output, indent=2, allow_nan=False)
    print(f"H06 passed={result['passed']} {result['passed_by_direction']} {args.output}")
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

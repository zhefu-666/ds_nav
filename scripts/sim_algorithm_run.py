#!/usr/bin/env python3
"""Run and score the standalone navigation development profile in a private simulator."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

import yaml

from sim_algorithm_assess import assess


ROOT = Path(__file__).resolve().parents[1]
FRAMEWORK = ROOT / 'src/algorithm_framework/ds_navigation_executor'
PROFILES = ROOT / 'config/algorithm_framework/profiles'
SIM_BRINGUP = ROOT / 'src/simulation_integration/huananhu_sim_bringup'
PROFILES_MAP = SIM_BRINGUP / 'maps'
NAVIGATION_CONFIG = SIM_BRINGUP / 'config/navigation_sim.yaml'


def run(args):
    directory = args.output.resolve()
    library = args.library.resolve(strict=True)
    directory.mkdir(parents=True)
    profile = args.profile.resolve(strict=True)
    cases = args.cases.resolve(strict=True)
    frozen = directory / 'cases.json'
    frozen.write_bytes(cases.read_bytes())
    resolved_profile = yaml.safe_load(profile.read_text())
    (directory / 'profile.yaml').write_bytes(profile.read_bytes())
    definition = json.loads(frozen.read_text())
    # Preserve the passage controller's existing 2850 s per-pass limit.
    # The owning recorder must also cover approach, transfer and relocalization.
    wall_budget = 2850 * args.tunnel_passes + 600 if args.tunnel_goal else max(440, 75 * len(definition['cases']))
    if args.tunnel_goal and args.live_map:
        raise ValueError('the first tunnel backend uses the audited static prior')
    crossing = any(item.get('crossing') for item in definition['cases'])
    if crossing and not args.live_map:
        raise ValueError('crossing fixture requires a live map')
    map_host = args.map_host.resolve(strict=True) if args.map_host else None
    map_params = None
    if args.live_map and not map_host:
        raise ValueError('--live-map requires an isolated --map-host')
    if map_host:
        original = yaml.safe_load(NAVIGATION_CONFIG.read_text())
        parameters = original['planner_server']['ros__parameters']['MincoPlanner']['rog_map']
        prior = parameters['projection']['prior_map']
        prior['yaml_path'] = str(PROFILES_MAP / 'rmul_2027.yaml')
        prior['pgm_path'] = str(PROFILES_MAP / 'rmul_2027.pgm')
        map_params = directory / 'rog_map.yaml'
        map_params.write_text(yaml.safe_dump({'ds_sim_rog_map': {'ros__parameters': {
            'use_sim_time': True, 'rog_map': parameters}}}))
    partition = 'ds_algorithm_' + uuid.uuid4().hex[:12]
    environment = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
                       IGN_PARTITION=partition, GZ_PARTITION=partition, IGN_IP='127.0.0.1',
                       GZ_IP='127.0.0.1', PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1')
    if args.crossing_step_2ms:
        if not crossing or args.domain not in (218, 219):
            raise ValueError('2 ms physics requires the isolated live crossing bench')
        environment['DS_CROSSING_STEP_2MS'] = '1'
    else:
        environment.pop('DS_CROSSING_STEP_2MS', None)
    bag_core_topics = ['/clock', '/tf', '/tf_static', '/sim/base_odom',
                       '/sim/localization_valid', '/sim/posture_ready', '/sim/control_status',
                       '/sim/control_mode', '/sim/auto_cmd_vel', '/sim/actuator_cmd_vel',
                       '/sim/ground_truth_odometry', '/assessment/body_contact_status',
                       '/livox/lidar', '/livox/imu']
    if args.live_map:
        bag_core_topics.extend(['/cloud_registered_full', '/algorithm_sim/rog_projection'])
    bag_topics = [*bag_core_topics, '/assessment/body_contacts',
                  '/joint_states', '/algorithm_sim/goal_pose', '/algorithm_sim/goal_status']
    if crossing:
        bag_topics.append('/assessment/algorithm_crossing_pose')
    if args.tunnel_goal:
        bag_topics.extend(['/sim/manual_cmd_vel', '/map'])
    owned = {}
    leftovers = []
    report = {'domain': args.domain, 'partition': partition, 'error': None, 'escalations': []}
    report['crossing_step_2ms'] = args.crossing_step_2ms
    watched = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    stop = None

    def interrupt(signum, _frame):
        nonlocal stop
        stop = signal.Signals(signum).name

    def start(name, command):
        report.setdefault('commands', {})[name] = list(map(str, command))
        with (directory / f'{name}.log').open('x') as log:
            owned[name] = subprocess.Popen(
                [str(item) for item in command], cwd=ROOT, env=environment,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        return owned[name]

    def sourced(*command):
        return ['bash', '-c', 'source /opt/ros/humble/setup.bash && '
                'source install/setup.bash && exec "$@"', '_', *command]

    def python(script, *command):
        return sourced('/usr/bin/python3', script, *command)

    def wait(predicate, limit, label):
        expires = time.monotonic() + limit
        while time.monotonic() < expires:
            if stop:
                raise InterruptedError(stop)
            for name in ('simulation', 'framework', 'map_host', 'recorder', 'bag', 'fixture_truth'):
                if name in owned and owned[name].poll() is not None:
                    raise RuntimeError(f'{name} exited ({owned[name].returncode}) during {label}')
            if predicate():
                print(label, flush=True)
                return
            time.sleep(.15)
        raise TimeoutError(label)

    def close(name):
        if name not in owned:
            return
        process = owned[name]
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(42. if name == 'simulation' else 12.)
        except subprocess.TimeoutExpired:
            report['escalations'].append(name)
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(5.)
        # The Python spawn resource tracker can exit a few milliseconds
        # after its owning process. Verify that the whole group disappears.
        deadline = time.monotonic() + 1.
        while True:
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return
            if time.monotonic() >= deadline:
                leftovers.append(name)
                return
            time.sleep(.025)

    file_set = [library, profile, cases, *sorted(FRAMEWORK.glob('*.py')),
                *sorted(FRAMEWORK.glob('*.cpp')), FRAMEWORK / 'CMakeLists.txt',
                *sorted((ROOT / 'src/simulation_integration/ds_algorithm_compat/include').rglob('*.hpp')),
                PROFILES_MAP / 'rmul_2027.yaml', PROFILES_MAP / 'rmul_2027.pgm',
                PROFILES_MAP / 'prior_map.pcd',
                ROOT / 'src/navigation/minco_controller/src/mpc_solver.cpp',
                ROOT / 'src/navigation/minco_planner/src/utils/minco.cpp',
                *[ROOT / 'scripts' / name for name in (
                    'sim_algorithm_assess.py', 'sim_algorithm_trial.py', 'sim_algorithm_run.py',
                    'sim_evidence_gate.py', 'sim_stop_assess.py', 'sim_trajectory_recorder.py',
                    'huananhu_sim.bash', 'sim_supervisor.py')],
                *[ROOT / 'src/simulation_integration' / name for name in (
                    'huananhu_sim_bridge/scripts/sim_command_gate.py',
                    'huananhu_sim_bridge/scripts/sim_state_adapter.py',
                    'huananhu_sim_bringup/launch/simulation.launch.py',
                    'huananhu_sim_bringup/config/state_contract.yaml')]]
    scene = resolved_profile['map']['scene']
    file_set.extend((profile.parent / scene[key]).resolve() for key in ('world', 'model'))
    if args.tunnel_goal:
        file_set.extend(ROOT / 'scripts' / name for name in
                        ('sim_tunnel_mission.py', 'sim_tunnel_passage.py', 'sim_mission_assess.py',
                          'sim_nav_trial.py'))
        file_set.append(SIM_BRINGUP / 'launch/spawn_robot.launch.py')
    if map_host:
        file_set.extend((map_host, map_params, NAVIGATION_CONFIG))
    search_binary = library.with_name('libds_algorithm_sim_search.so')
    if search_binary.is_file():
        file_set.append(search_binary)
    with (directory / 'sha256.json').open('x') as output:
        json.dump({str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in file_set},
                  output, indent=2)
    previous_signals = {sig: signal.signal(sig, interrupt) for sig in watched}
    try:
        start('framework', python(FRAMEWORK / 'executor.py', '--profile', profile,
                                  '--library', library, '--trace', directory / 'framework.jsonl',
                                  '--run-id', directory.name,
                                  *(['--predict-motion'] if args.predict_motion else []),
                                  *(['--live-projection'] if args.live_map else []),
                                  *(['--capture-overlay'] if args.live_map and args.record_bag else []),
                                  *(['--publish-prior'] if args.tunnel_goal else [])))
        wait(lambda: 'FRAMEWORK_INITIALIZED' in (directory / 'framework.log').read_text(errors='replace'),
             20., 'framework initialized')
        start('simulation', [ROOT / 'scripts/huananhu_sim.bash', '--headless', '--no-navigation',
                             '--real-time-factor', str(args.pacing), '--shutdown-report',
                             directory / 'shutdown.json',
                             *(['--wheel-proportional-gain', str(args.wheel_proportional_gain)]
                               if args.wheel_proportional_gain is not None else []),
                             *(['--spawn-pose', json.dumps(args.spawn_pose),
                                '--initial-imu-pose', json.dumps(args.initial_imu_pose)]
                               if args.spawn_pose else [])])
        if map_host:
            start('map_host', sourced(map_host, '--ros-args', '--params-file', map_params))
        wait(lambda: 'FRAMEWORK_READY' in (directory / 'framework.log').read_text(errors='replace'),
             120., 'framework ready with live localization, posture and gate')
        if crossing:
            remote = '/model/algorithm_bench_cross/pose'
            start('fixture_truth', sourced('/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge',
                                          remote + '@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
                                          '--ros-args', '-r', remote + ':=/assessment/algorithm_crossing_pose'))
        start('recorder', python(ROOT / 'scripts/sim_trajectory_recorder.py', '--mode', 'prior',
                                 '--duration', str(wall_budget + 80), '--out', directory / 'trajectory.jsonl',
                                 '--warmup-seconds', '2', '--ready-file', directory / 'ready.json',
                                 *(['--crossing-fixture'] if crossing else [])))
        wait(lambda: (directory / 'ready.json').exists(), 35., 'independent truth/contacts recorder ready')
        if args.record_bag:
            bag_directory = directory / 'rosbag'
            start('bag', sourced('ros2', 'bag', 'record', '--include-hidden-topics',
                                 '--storage', 'sqlite3', '-o', bag_directory, *bag_topics))

            def bag_ready():
                log = (directory / 'bag.log').read_text(errors='replace')
                return all(f"Subscribed to topic '{topic}'" in log for topic in bag_core_topics
                           if topic != '/sim/control_mode')

            wait(bag_ready, 20., 'ROS bag core subscriptions established')
        if args.tunnel_goal:
            trial_command = python(ROOT / 'scripts/sim_tunnel_mission.py', '--algorithm-static',
                                   '--tunnel', args.tunnel, '--passes', args.tunnel_passes,
                                   '--goal', *args.tunnel_goal,
                                   '--out', directory / 'mission')
        else:
            trial_command = python(ROOT / 'scripts/sim_algorithm_trial.py', frozen,
                                   directory / 'trial.json', *(['--observe-map'] if map_host else []),
                                   *(['--framework-pid', owned['framework'].pid]
                                     if any(item.get('fault') == 'planner_timeout'
                                            for item in definition['cases']) else []))
        trial = start('trial', trial_command)
        wait(lambda: trial.poll() is not None, wall_budget, 'trial complete')
        report['trial_returncode'] = trial.returncode
    except (TimeoutError, RuntimeError, InterruptedError, OSError) as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        for name in ('trial', 'framework', 'recorder', 'map_host', 'bag', 'fixture_truth'):
            close(name)
        if not stop and owned.get('simulation') is not None and owned['simulation'].poll() is None:
            # Ask Gazebo to stop on this run's partition before falling back to signals.
            service = ['ign', 'service', '--service', '/server_control',
                       '--reqtype', 'ignition.msgs.ServerControl',
                       '--reptype', 'ignition.msgs.Boolean',
                       '--timeout', '5000', '--req', 'stop: true']
            report['commands']['gazebo_stop'] = service
            try:
                stop_reply = subprocess.run(service, cwd=ROOT, env=environment,
                                            capture_output=True, text=True, timeout=7., check=False)
                report['gazebo_stop'] = {'status': stop_reply.returncode,
                                         'response': stop_reply.stdout.strip(),
                                         'stderr': stop_reply.stderr.strip()}
                owned['simulation'].wait(timeout=8.)
            except (OSError, subprocess.TimeoutExpired) as exc:
                report['gazebo_stop_error'] = str(exc)
        close('simulation')
        report['remaining_groups'] = leftovers
        report['returncodes'] = {name: process.returncode for name, process in owned.items()}
        for sig, handler in previous_signals.items():
            signal.signal(sig, handler)
        with (directory / 'run.json').open('x') as stream:
            json.dump(report, stream, indent=2)
    result_file = directory / ('mission/result.json' if args.tunnel_goal else 'trial.json')
    if report['error'] or report['escalations'] or leftovers or not result_file.is_file():
        print(json.dumps(report, ensure_ascii=False), file=sys.stderr)
        return 1
    if args.tunnel_goal:
        from sim_mission_assess import assess as assess_mission
        assessment = assess_mission(directory, expected_passes=args.tunnel_passes)
        assessment['admission'] = 'NOT_ADMITTED_DEVELOPMENT_ONLY'
    else:
        assessment = assess(directory)
    if args.record_bag:
        metadata = directory / 'rosbag' / 'metadata.yaml'
        bag_report = {'message_counts': {}, 'missing_or_empty': list(bag_core_topics)}
        if metadata.is_file():
            storage = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
            counts = {entry['topic_metadata']['name']: entry['message_count']
                      for entry in storage['topics_with_message_count']}
            bag_report = {
                'message_counts': counts,
                'missing_or_empty': [topic for topic in bag_core_topics if not counts.get(topic)],
                'storage_files_present': bool(storage['relative_file_paths']) and all(
                    (metadata.parent / filename).is_file() for filename in storage['relative_file_paths']),
            }
        assessment['rosbag'] = bag_report
        if crossing and not bag_report['message_counts'].get('/assessment/algorithm_crossing_pose'):
            bag_report['missing_or_empty'].append('/assessment/algorithm_crossing_pose')
        if bag_report['missing_or_empty'] or not bag_report.get('storage_files_present'):
            assessment['reasons'].append('rosbag_evidence_incomplete')
            assessment['passed'] = False
    with (directory / 'assessment.json').open('x') as stream:
        json.dump(assessment, stream, indent=2, allow_nan=False)
    print(f'Development assessment passed={assessment["passed"]} {directory}')
    return 0 if assessment['passed'] else 1


def validate(args):
    """Load the same profile and plugins without starting ROS or Gazebo."""
    sys.path.insert(0, str(FRAMEWORK))
    from plugins import Profile

    library = args.library.resolve(strict=True)
    profile = Profile(args.profile)
    grid = profile.grid()
    controller = profile.plugin('controller', profile, library)
    if profile.pipeline == 'direct_trajectory':
        planners = [profile.plugin('direct', profile, library)]
    else:
        planners = [profile.plugin(role, profile, library) for role in ('search', 'trajectory')]
    scenario = json.loads(args.cases.read_text())
    if scenario['schema_version'] != 1 or not scenario['cases']:
        raise ValueError('scenario must have version 1 and at least one case')
    if args.live_map and args.map_host is None:
        raise ValueError('a live map requires its standalone host')
    if args.map_host is not None and (not args.map_host.is_file() or not os.access(args.map_host, os.X_OK)):
        raise ValueError('map host is missing or cannot be executed')
    names = set()
    for case in scenario['cases']:
        name, target, status = case['name'], case['target'], case['expect']
        if name in names or status not in ('succeeded', 'canceled', 'aborted', 'rejected'):
            raise ValueError(f'invalid or duplicate case {name}')
        names.add(name)
        if len(target) != 3 or not all(math.isfinite(value) for value in target):
            raise ValueError(f'nonfinite or malformed target in {name}')
        # Rejected targets are deliberate negative cases. Live blocked goals
        # use the immutable guard here and the live map only when executed.
        if status != 'rejected' and not args.tunnel_goal and not grid.contains(target[:2]):
            raise ValueError(f'case {name} aims outside the static motion guard')
        if (case.get('obstacle') or case.get('crossing')) and not args.live_map:
            raise ValueError(f'case {name} requires live mapping')
    print(json.dumps({'valid': True, 'mode': 'dry_run', 'profile': profile.data['name'],
                      'plugins': [type(plugin).__name__ for plugin in [*planners, controller]],
                      'map_version': grid.version, 'scenario': str(args.cases.resolve()),
                      'domain': args.domain, 'output': str(args.output.resolve())}, indent=2))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--domain', choices=(218, 219, 220, 221), default=218, type=int)
    parser.add_argument('--pacing', type=float, default=.4)
    parser.add_argument('--profile', type=Path, default=PROFILES / 'b_static_sim.yaml')
    parser.add_argument('--map-host', type=Path, help='run standalone ROGMap in observation mode')
    parser.add_argument('--crossing-step-2ms', action='store_true', help='use 2 ms Fortress physics in the live crossing bench')
    parser.add_argument('--predict-motion', action='store_true', help='predict compact live ROGMap clusters')
    parser.add_argument('--live-map', action='store_true',
                        help='apply fresh ROGMap occupancy to planning and control')
    parser.add_argument('--tunnel-goal', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--wheel-proportional-gain', type=float,
                        help='reproduce a previous isolated roller-drive test setting')
    parser.add_argument('--tunnel', choices=('east', 'west'), default='east')
    parser.add_argument('--tunnel-passes', type=int, choices=(1, 3, 5, 7, 9), default=1)
    parser.add_argument('--spawn-pose', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'YAW'))
    parser.add_argument('--initial-imu-pose', nargs=6, type=float,
                        metavar=('X', 'Y', 'Z', 'ROLL', 'PITCH', 'YAW'))
    parser.add_argument('--dry-run', action='store_true', help='validate without starting processes')
    parser.add_argument('--record-bag', action='store_true')
    parser.add_argument('--cases', type=Path, default=PROFILES / 'b_static_development_cases.json')
    args = parser.parse_args()
    if args.predict_motion and not args.live_map:
        parser.error('--predict-motion requires --live-map')
    if args.wheel_proportional_gain is not None and (
            not args.tunnel_goal or not math.isfinite(args.wheel_proportional_gain)
            or not 0. < args.wheel_proportional_gain <= 2.):
        parser.error('wheel gain must be in (0,2] and requires a tunnel trial')
    if (args.spawn_pose is None) != (args.initial_imu_pose is None):
        parser.error('custom prior spawn requires both spawn and initial IMU poses')
    if (args.spawn_pose is not None or args.tunnel_passes != 1) and not args.tunnel_goal:
        parser.error('spawn pose and multiple passages require a tunnel trial')
    if args.spawn_pose and not all(map(math.isfinite, args.spawn_pose + args.initial_imu_pose)):
        parser.error('custom poses must have finite coordinates')
    if (not math.isfinite(args.pacing) or args.pacing <= 0.
            or (args.tunnel_goal and not all(map(math.isfinite, args.tunnel_goal)))):
        parser.error('finite tunnel goal and positive finite pacing required')
    if args.output.exists():
        parser.error('output directory already exists')
    if args.dry_run:
        try:
            return validate(args)
        except (KeyError, TypeError, ValueError, OSError, ImportError, AttributeError) as exc:
            parser.error(str(exc))
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())

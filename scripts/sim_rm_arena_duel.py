#!/usr/bin/env python3
"""Headless Fortress duel with isolated navigation hosts, real command gates and truth odometry."""
import argparse
from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Bool, Float64, String
import yaml

from sim_arena_duel import Duel, ROBOTS, ROOT, SPAWNS
from sim_rm_referee import Referee, require_isolation

SIM = ROOT / 'src/simulation_integration'
RESOURCES = SIM / 'huananhu_sim_resources'
MODEL = SIM / 'wheel_legged_description'
OUT = ROOT / 'artifacts/algorithm_framework_20261220'
PROFILES = ROOT / 'config/algorithm_framework/profiles'
FRAMEWORK = ROOT / 'src/algorithm_framework/ds_navigation_executor'
sys.path.insert(0, str(FRAMEWORK))
PROFILE = {'F': 'f_wheel_legged_sim.yaml', 'B': 'b_static_sim.yaml'}
SPEC = {'F': 'wheel_legged_v1', 'B': 'huananhu_omni'}


def model_for(name, profile, spawn):
    model = ET.parse(MODEL / 'models/wheel_legged_v1/model.sdf').find('model')
    model.set('name', name)
    ET.SubElement(model, 'pose').text = f'{spawn[0]} {spawn[1]} .081 0 0 {spawn[2]}'
    for topic in model.iter('topic'):
        topic.text = '/' + name + '/' + topic.text.split('/')[-1]
    for frame in model.iter('ignition_frame_id'):
        frame.text = name + '/' + frame.text
    if name.startswith('red'):
        for visual in model.findall("link[@name='chassis']/visual"):
            color = visual.find('material/diffuse')
            if color is not None:
                color.text = '1 .09 .05 1' if visual.get('name').startswith('armor') else '.58 .08 .06 1'
    if profile == 'B':
        spec = yaml.safe_load((PROFILES.parent / 'robots/huananhu_omni.yaml').read_text())
        bounds = [(min(axis), max(axis)) for axis in zip(*spec['footprint'])]
        body = model.find("link[@name='chassis']/collision[@name='body']")
        body.find('geometry/box/size').text = ' '.join(str(high-low) for low, high in bounds) + ' .07'
        ET.SubElement(body, 'pose').text = ' '.join(str((high+low)/2) for low, high in bounds) + ' 0 0 0 0'
        for child in list(model):
            if child.get('name', '').startswith(('left_', 'right_')) or child.findtext('joint_name', '').startswith(('left_', 'right_')):
                model.remove(child)
        for link in model.findall('link'):
            ET.SubElement(link, 'gravity').text = 'false'
        plugin = ET.SubElement(model, 'plugin', filename='ignition-gazebo-velocity-control-system',
                               name='ignition::gazebo::systems::VelocityControl')
        ET.SubElement(plugin, 'topic').text = f'/{name}/actuator_cmd_vel'
    plugin = ET.SubElement(model, 'plugin', filename='ignition-gazebo-odometry-publisher-system',
                           name='ignition::gazebo::systems::OdometryPublisher')
    ET.SubElement(plugin, 'odom_topic').text = f'/{name}/truth'
    ET.SubElement(plugin, 'odom_publish_frequency').text = '50'
    ET.SubElement(plugin, 'odom_frame').text = 'map'
    ET.SubElement(plugin, 'robot_base_frame').text = 'base_footprint'
    return model


def scene(directory, profiles, spawns=SPAWNS):
    tree = ET.parse(RESOURCES / 'worlds/rmul_2027_world.sdf')
    world = tree.find('world')
    world.remove(world.find("plugin[@name='ignition::gazebo::systems::Sensors']"))
    tree.getroot().set('version', '1.8')
    template = yaml.safe_load((MODEL / 'bridge.yaml').read_text())
    entries = [row for row in template if row['ros_topic_name'] == '/clock']
    for name, profile in profiles.items():
        world.append(model_for(name, profile, spawns[name]))
        for row in template:
            topic = row['gz_topic_name'].split('/')[-1]
            if topic in ('points', 'clock') or profile == 'B' and topic.startswith(('left_', 'right_')):
                continue
            remote = f'/{name}/{topic}'
            local = f'/{name}/joint_states' if topic == 'joint_state' else remote
            entries.append(dict(row, gz_topic_name=remote, ros_topic_name=local))
        if profile == 'B':
            entries.append(dict(ros_topic_name=f'/{name}/actuator_cmd_vel', gz_topic_name=f'/{name}/actuator_cmd_vel',
                                direction='ROS_TO_GZ', ros_type_name='geometry_msgs/msg/Twist', gz_type_name='ignition.msgs.Twist'))
        entries.append(dict(ros_topic_name=f'/{name}/truth', gz_topic_name=f'/{name}/truth',
                            direction='GZ_TO_ROS', ros_type_name='nav_msgs/msg/Odometry', gz_type_name='ignition.msgs.Odometry'))
    tree.write(directory / 'arena.sdf', encoding='utf-8', xml_declaration=True)
    (directory / 'bridge.yaml').write_text(yaml.safe_dump(entries))


def ros_args(name):
    args = ['--ros-args', '-r', '__ns:=/' + name]
    groups = {'sim': 'auto_cmd_vel actuator_cmd_vel manual_cmd_vel base_odom control_mode control_status localization_valid posture_ready leg_height',
              'algorithm_sim': 'goal_pose goal_status cancel_goal ready replan target_height',
              'wheel_legged': 'left_wheel_velocity right_wheel_velocity left_leg_position right_leg_position',
              'assessment': 'body_contacts', 'livox': 'imu'}
    for prefix, topics in groups.items():
        for topic in topics.split():
            args.extend(['-r', f'/{prefix}/{topic}:=/{name}/{topic}'])
    for topic in ('tf', 'tf_static', 'joint_states'):
        args.extend(['-r', f'/{topic}:=/{name}/{topic}'])
    return args


def side(name, profile, library, directory):
    from executor import Navigation
    from plugins import Profile
    from sim_command_gate import CommandGate
    from sim_wheel_legged_adapter import WheelLeggedAdapter

    class ArenaNavigation(Navigation):
        def receive_base(self, msg):
            self.pending_base = msg

        def control(self):
            sample = getattr(self, 'pending_base', None)
            if sample is not None:
                stamp = sample.header.stamp
                if stamp.sec * 10**9 + stamp.nanosec <= self.get_clock().now().nanoseconds:
                    super().receive_base(sample)
                    self.pending_base = None
            super().control()

        def receive_mode(self, msg):
            if msg.data == 'auto' and self.mode in ('estop', 'manual'):
                self.modes.publish(String(data='disabled'))
                return
            super().receive_mode(msg)

        def create_service(self, srv_type, srv_name, *args, **kwargs):
            if srv_name.startswith('/algorithm_sim/cancel_goal/'):
                srv_name = srv_name.replace('/algorithm_sim/', f'/{name}/', 1)
            return super().create_service(srv_type, srv_name, *args, **kwargs)

        def get_publishers_info_by_topic(self, topic_name, no_mangle=False):
            return super().get_publishers_info_by_topic(self.resolve_topic_name(topic_name), no_mangle)

    require_isolation()
    rclpy.init(args=ros_args(name), signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with (directory / (name + '.jsonl')).open('x', buffering=1) as trace:
        host = ArenaNavigation(Profile(PROFILES / PROFILE[profile]), library, trace, name)
        try:
            gate = CommandGate()
            def inhibit_on_death(msg):
                if not json.loads(msg.data)['alive']:
                    host.finish('CANCELED', 'eliminated')
                    gate.on_mode(String(data='disabled'))

            gate.create_subscription(String, 'referee_state', inhibit_on_death, 10)
            nodes = [host, gate]
            if profile == 'F':
                nodes.append(WheelLeggedAdapter())
            else:
                posture = gate.create_publisher(Bool, 'posture_ready', 1)
                gate.create_subscription(JointState, 'joint_states', lambda msg:
                                         posture.publish(Bool(data=bool(msg.name))), qos_profile_sensor_data)
            for node in nodes:
                executor.add_node(node)
            while not stopping:
                executor.spin_once(timeout_sec=.05)
        finally:
            host.finish('CANCELED', 'arena_shutdown')
            host.planner.close()
            for node in executor.get_nodes():
                node.destroy_node()
            executor.shutdown()
            rclpy.try_shutdown()


class Monitor(Node):
    def __init__(self, profiles):
        super().__init__('arena_observer')
        self.frames, self.commands, self.joints, self.status = [], {}, {}, {}
        self.poses, self.valid = {}, {}
        self.heights, self.speed, self.contacts = {}, {}, dict.fromkeys(profiles, 0)
        self.telemetry = []
        self.enabled = False
        self.create_subscription(String, '/rm_referee/match_state', self.capture, 50)
        for name in profiles:
            prefix = '/' + name + '/'
            self.poses[name] = self.create_publisher(Odometry, prefix + 'base_odom', 10)
            self.valid[name] = self.create_publisher(Bool, prefix + 'localization_valid', 10)
            self.create_subscription(Odometry, prefix + 'truth', lambda msg, key=name: self.truth(key, msg),
                                     qos_profile_sensor_data)
            self.create_subscription(Twist, prefix + 'actuator_cmd_vel', lambda msg, key=name:
                                     self.commands.update({key: (msg.linear.x, msg.linear.y, msg.angular.z)}), 10)
            self.create_subscription(JointState, prefix + 'joint_states', lambda msg, key=name:
                                     self.joints.update({key: dict(zip(msg.name, msg.position))}), qos_profile_sensor_data)
            self.create_subscription(String, prefix + 'control_status', lambda msg, key=name:
                                     self.status.update({key: msg.data}), 10)
            self.create_subscription(Contacts, prefix + 'body_contacts', lambda msg, key=name:
                                     self.contacts.update({key: self.contacts[key] + len(msg.contacts)}),
                                     qos_profile_sensor_data)
            self.create_subscription(Float64, prefix + 'target_height', lambda msg, key=name:
                                     self.heights.update({key: msg.data}), 1)

    def truth(self, name, msg):
        if not self.enabled:
            return
        if msg.header.frame_id != 'map' or msg.child_frame_id != 'base_footprint':
            raise ValueError((msg.header.frame_id, msg.child_frame_id))
        self.poses[name].publish(msg)
        twist = msg.twist.twist
        self.speed[name] = (math.hypot(twist.linear.x, twist.linear.y), abs(twist.angular.z))
        self.valid[name].publish(Bool(data=True))

    def capture(self, msg):
        frame = json.loads(msg.data)
        self.frames.append(frame)
        self.telemetry.append(dict(**frame, commands=self.commands.copy(), joints=self.joints.copy(),
                                   gate=self.status.copy(), speed=self.speed.copy(), contacts=self.contacts.copy(),
                                   height_reference=self.heights.copy()))

    def graph(self, profiles):
        topics = ['/clock', '/rm_referee/match_state']
        for name, profile in profiles.items():
            topics.extend(f'/{name}/{topic}' for topic in (
                'auto_cmd_vel', 'actuator_cmd_vel', 'base_odom', 'truth', 'goal_pose', 'goal_status',
                'joint_states', 'control_mode', 'fire_cmd', 'gimbal_cmd', 'posture_ready', 'referee_state',
                'gimbal_yaw_position', 'gimbal_pitch_position'))
            if profile == 'F':
                topics.extend(f'/{name}/{topic}' for topic in ('target_height', 'leg_height',
                              'left_wheel_velocity', 'right_wheel_velocity', 'left_leg_position', 'right_leg_position'))
        return {topic: [info.node_namespace.rstrip('/') + '/' + info.node_name
                        for info in self.get_publishers_info_by_topic(topic)] for topic in topics}


def evaluate(monitor, duel, profiles):
    graph = monitor.graph(profiles)
    frames = monitor.frames
    checks = dict(unique_publishers=all(len(nodes) == 1 for nodes in graph.values()),
                  body_contact_free=not any(monitor.contacts.values()),
                  no_failed_goals=not any(row.get('status') in ('REJECTED', 'FAILED') for row in duel.history),
                  blocked=any(event['result'] == 'blocked' for frame in frames for event in frame['events']))
    for name in profiles:
        checks[name + '_owners'] = all(graph[f'/{name}/{topic}'] == [f'/{name}/{owner}']
                                        for topic, owner in [('auto_cmd_vel', 'ds_sim_navigation'),
                                                             ('actuator_cmd_vel', 'sim_command_gate'),
                                                             ('goal_status', 'ds_sim_navigation')])
        poses = [row['robots'][name]['pose'] for row in frames if row['robots'][name]['pose']]
        events = [event for frame in frames for event in frame['events'] if event['shooter'] == name]
        checks[name + '_spawn'] = bool(poses and math.dist(poses[0][:2], SPAWNS[name][:2]) < .05)
        checks[name + '_navigation'] = (any(row.get('status') == 'SUCCEEDED' and row['robot'] == name
                                           for row in duel.history) and bool(poses)
                                         and max(math.dist(pose[:2], poses[0][:2]) for pose in poses) > .5)
        checks[name + '_hit'] = any(event['result'] == 'hit' and event['hp'] < 400 for event in events)
        checks[name + '_score_heat'] = any(frame['robots'][name]['heat'] > 0 and
                                           frame['robots'][name]['score'] > 0 for frame in frames)
        checks[name + '_gimbal_feedback'] = any(
            abs(row['joints'].get(name, {}).get('gimbal_yaw_joint', 0.)) > .1 and
            'gimbal_pitch_joint' in row['joints'][name] for row in monitor.telemetry)
        if profiles[name] == 'F':
            commands = [row['commands'][name] for row in monitor.telemetry if name in row['commands']]
            checks[name + '_differential'] = bool(commands) and all(cmd[1] == 0 for cmd in commands)
    return checks, graph


def stop_group(process):
    for sig, wait in ((signal.SIGINT, 4.), (signal.SIGTERM, 2.), (signal.SIGKILL, 1.)):
        try:
            if sig == signal.SIGINT and process.poll() is None:
                process.send_signal(sig)
            else:
                os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        until = time.monotonic() + wait
        while time.monotonic() < until:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return True
            time.sleep(.05)
    process.poll()
    try:
        os.killpg(process.pid, 0)
    except ProcessLookupError:
        return True
    return False


def run(args, profiles, spawns=SPAWNS, controller=Duel, assess=evaluate):
    directory = args.output.resolve()
    directory.mkdir(parents=True, exist_ok=False)
    partition = f'rm_duel_{os.getpid()}_{time.time_ns()}'
    os.environ.update(ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(directory / 'ros'),
                      IGN_PARTITION=partition, GZ_PARTITION=partition, IGN_IP='127.0.0.1', GZ_IP='127.0.0.1',
                      IGN_GAZEBO_RESOURCE_PATH=str(RESOURCES / 'models'), OPENBLAS_NUM_THREADS='1',
                      IGN_HOMEDIR=str(directory), GZ_HOMEDIR=str(directory))
    require_isolation()
    scene(directory, profiles, spawns)
    processes = {}
    report = dict(domain=219, localhost_only=True, partition=partition, profiles=profiles,
                  specs={name: SPEC[profile] for name, profile in profiles.items()}, duration_s=args.duration,
                  backend='Gazebo Fortress; simulator truth odometry; F wheel physics, B velocity proxy; planar commanded aim',
                  checks={}, result='NEEDS_FIX')
    with ExitStack() as stack:
        def interrupt(*_):
            raise KeyboardInterrupt

        stack.callback(signal.signal, signal.SIGTERM, signal.signal(signal.SIGTERM, interrupt))

        def start(key, command):
            stream = stack.enter_context((directory / (key + '.log')).open('x'))
            env = dict(os.environ, HOME=str(directory)) if key == 'gazebo' else None
            processes[key] = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                              start_new_session=True, env=env)

        rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'],
                   signal_handler_options=SignalHandlerOptions.NO)
        executor = SingleThreadedExecutor()
        monitor = Monitor(profiles)
        executor.add_node(monitor)
        duel = None
        try:
            for _ in range(20):
                executor.spin_once(timeout_sec=.05)
            occupied = [topic for topic, publishers in monitor.graph(profiles).items()
                        if publishers and not all(item == '/arena_observer' for item in publishers)]
            if occupied:
                raise RuntimeError(f'occupied simulation domain: {occupied}')
            monitor.enabled = True
            referee = Referee()
            duel = controller(referee.match.prior, wall_probe=True)
            executor.add_node(referee)
            executor.add_node(duel)
            for name in profiles:
                start(name, [sys.executable, '-B', __file__, '--side', name, '--blue', args.blue,
                             '--red', args.red, '--output', directory, '--library', args.library])
            start('bridge', ['/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge', '--ros-args',
                             '-p', 'config_file:=' + str(directory / 'bridge.yaml')])
            start('gazebo', ['ign', 'gazebo', '-r', '-s', str(directory / 'arena.sdf')])
            deadline = time.monotonic() + 30 + 3 * args.duration
            started = time.monotonic()
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.05)
                stopped = [key for key, process in processes.items() if process.poll() is not None]
                if stopped:
                    raise RuntimeError(f'process stopped: {stopped}')
                if duel.started is not None and monitor.frames and monitor.frames[-1]['time'] - duel.started >= args.duration:
                    report['checks']['timed_match'] = True
                    break
                if duel.started is None and time.monotonic() - started > 25:
                    raise RuntimeError(f'not ready: {duel.ready}, gate={monitor.status}, joints={monitor.joints}')
            else:
                raise TimeoutError('match clock stalled')
        except (Exception, KeyboardInterrupt) as exc:
            report['error'] = repr(exc)
        finally:
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            if duel is not None:
                try:
                    checks, report['publishers'] = assess(monitor, duel, profiles)
                    report['checks'].update(checks)
                except Exception as exc:
                    report['assessment_error'] = repr(exc)
                    report['checks']['assessment'] = False
                report['goals'] = duel.history
                report['started'] = duel.started
            report['final'] = monitor.frames[-1] if monitor.frames else None
            report['groups_exited'] = {key: stop_group(process) for key, process in processes.items()}
            report['pids'] = {key: process.pid for key, process in processes.items()}
            for node in executor.get_nodes():
                node.destroy_node()
            executor.shutdown()
            rclpy.try_shutdown()
            report['exit_codes'] = {key: process.poll() for key, process in processes.items()}
            report['checks']['shutdown_clean'] = all(report['groups_exited'].values()) and not any(report['exit_codes'].values())
            if 'error' not in report and all(report['checks'].values()):
                report['result'] = 'PASS'
            files = [directory / 'arena.sdf', directory / 'bridge.yaml', args.library, Path(__file__),
                     Path(__file__).with_name('sim_arena_duel.py'), SIM / 'huananhu_sim_bridge/scripts/sim_rm_referee.py',
                     args.library.with_name('libds_algorithm_sim_search.so'),
                     *[FRAMEWORK / file for file in ('executor.py', 'plugins.py', 'wheel_legged.py')],
                     *[SIM / 'huananhu_sim_bringup/maps' / ('rmul_2027.' + ext) for ext in ('pgm', 'yaml')],
                     *[PROFILES.parent / 'robots' / (SPEC[key] + '.yaml') for key in set(profiles.values())],
                     *[PROFILES / PROFILE[key] for key in set(profiles.values())]]
            report['sha256'] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in files}
            report['telemetry'] = monitor.telemetry
            (directory / 'match_report.json').write_text(json.dumps(report, allow_nan=False))
            print(report['result'], report.get('error'), report['checks'])
    return report['result'] == 'PASS'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=OUT / 'rm_arena_duel_01')
    parser.add_argument('--duration', type=float, default=26.)
    parser.add_argument('--library', type=Path, default=OUT / 'build_isolated/libds_algorithm_sim_native.so')
    parser.add_argument('--side', choices=ROBOTS, help=argparse.SUPPRESS)
    for color in ('blue', 'red'):
        parser.add_argument('--' + color, choices=PROFILE, default='F')
        parser.add_argument('--' + color + '-spec', choices=SPEC.values())
    args = parser.parse_args()
    profiles = dict(zip(ROBOTS, (args.blue, args.red)))
    if not 0 < args.duration <= 600 or not args.library.is_file():
        parser.error('provide an existing native library and duration in (0,600]')
    if args.blue_spec not in (None, SPEC[args.blue]) or args.red_spec not in (None, SPEC[args.red]):
        parser.error('incompatible profile and robot spec')
    if args.side:
        side(args.side, profiles[args.side], args.library.resolve(), args.output)
    else:
        sys.exit(not run(args, profiles))

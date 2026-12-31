#!/usr/bin/env python3
"""Send development goals to the independent executor; collect no ground truth."""
import argparse
import json
import math
from pathlib import Path
import os
import subprocess
import signal
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/algorithm_framework/ds_navigation_executor'))
from task_protocol import TaskClient, TaskGoal, TERMINAL


def fixture_command(spec, spawn):
    if (os.environ.get('ROS_DOMAIN_ID') not in ('218', '219', '220', '221')
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or not os.environ.get('IGN_PARTITION', '').startswith('ds_algorithm_')
            or spec['name'] not in ('algorithm_bench_block', 'algorithm_bench_cross')):
        raise ValueError('fixture service requires an isolated algorithm simulator')
    if spawn:
        pose = ' '.join(str(float(value)) for value in spec['pose'])
        size = ' '.join(str(float(value)) for value in spec['size'])
        geometry = f'<geometry><box><size>{size}</size></box></geometry>'
        moving = spec['name'] == 'algorithm_bench_cross'
        plugins = ''
        if moving:
            speed = float(spec['speed_m_s'])
            if not math.isfinite(speed) or not 0.05 <= speed <= 0.2:
                raise ValueError('invalid crossing fixture speed')
            plugins = (
                '<plugin filename="ignition-gazebo-velocity-control-system" '
                'name="gz::sim::systems::VelocityControl">'
                f'<initial_linear>{speed} 0 0</initial_linear></plugin>'
                '<plugin filename="ignition-gazebo-pose-publisher-system" '
                'name="gz::sim::systems::PosePublisher">'
                '<publish_nested_model_pose>true</publish_nested_model_pose>'
                '<publish_model_pose>true</publish_model_pose>'
                '<publish_link_pose>false</publish_link_pose>'
                '<use_pose_vector_msg>true</use_pose_vector_msg>'
                '<update_frequency>20</update_frequency></plugin>')
        sdf = (f'<sdf version="1.8"><model name="{spec["name"]}"><static>{str(not moving).lower()}</static>'
               f'<pose>{pose} 0 0 0</pose><link name="box"><gravity>false</gravity>'
               f'<collision name="collision">{geometry}</collision>'
               f'<visual name="visual">{geometry}</visual></link>{plugins}</model></sdf>')
        service, message = 'create', 'EntityFactory'
        request = 'sdf: ' + json.dumps(sdf) + ' allow_renaming: false'
    else:
        service, message = 'remove', 'Entity'
        request = 'name: ' + json.dumps(spec['name']) + ' type: MODEL'
    result = subprocess.run(
        ['ign', 'service', '--service', '/world/default/' + service,
         '--reqtype', 'ignition.msgs.' + message, '--reptype', 'ignition.msgs.Boolean',
         '--timeout', '2000', '--req', request],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=4., check=False)
    if result.returncode or 'data: true' not in result.stdout:
        raise RuntimeError(f'Gazebo {service} failed for development fixture: {result.stdout.strip()}')
    return result.stdout.strip()


def pause_world(value):
    if (os.environ.get('ROS_DOMAIN_ID') not in ('218', '219', '220', '221')
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or not os.environ.get('IGN_PARTITION', '').startswith('ds_algorithm_')):
        raise ValueError('clock fault requires an isolated algorithm simulation')
    result = subprocess.run(
        ['ign', 'service', '--service', '/world/default/control',
         '--reqtype', 'ignition.msgs.WorldControl', '--reptype', 'ignition.msgs.Boolean',
         '--timeout', '2000', '--req', f'pause: {str(value).lower()}'],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=4., check=False)
    if result.returncode or 'data: true' not in result.stdout:
        raise RuntimeError(f'Gazebo pause={value} failed: {result.stdout.strip()}')
    return result.stdout.strip()


def exit_owned_pointlio():
    partition = os.environ.get('IGN_PARTITION', '')
    if (os.environ.get('ROS_DOMAIN_ID') not in ('218', '219', '220', '221')
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or not partition.startswith('ds_algorithm_')):
        raise ValueError('fault injection requires an isolated algorithm simulator')
    candidates = []
    expected = b'IGN_PARTITION=' + partition.encode()
    try:
        for directory in Path('/proc').glob('[0-9]*'):
            descriptor = None
            try:
                argv0 = (directory / 'cmdline').read_bytes().split(b'\x00', 1)[0]
                if Path(os.fsdecode(argv0)).name != 'pointlio_mapping':
                    continue
                descriptor = os.pidfd_open(int(directory.name))
                argv0 = (directory / 'cmdline').read_bytes().split(b'\x00', 1)[0]
                if (Path(os.fsdecode(argv0)).name == 'pointlio_mapping'
                        and expected in (directory / 'environ').read_bytes().split(b'\x00')):
                    candidates.append((int(directory.name), descriptor))
                    descriptor = None
            except OSError:
                continue
            finally:
                if descriptor is not None:
                    os.close(descriptor)
        if len(candidates) != 1:
            raise RuntimeError('expected exactly one Point-LIO process from the current run')
        pid, descriptor = candidates[0]
        signal.pidfd_send_signal(descriptor, signal.SIGINT)
        return pid
    finally:
        for _, descriptor in candidates:
            os.close(descriptor)


def pause_owned_planner(framework_pid):
    if framework_pid is None or os.environ.get('ROS_DOMAIN_ID') not in ('218', '219', '220', '221'):
        raise ValueError('planner fault requires the isolated framework owner')
    partition = os.environ.get('IGN_PARTITION', '')
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not partition.startswith('ds_algorithm_'):
        raise ValueError('planner fault requires an isolated simulation partition')
    key = ('IGN_PARTITION=' + partition).encode()
    parent = Path('/proc') / str(framework_pid)
    if key not in (parent / 'environ').read_bytes().split(b'\x00'):
        raise ValueError('framework process does not belong to this simulation')
    children = (parent / 'task' / str(framework_pid) / 'children').read_text().split()
    candidates = []
    for child in children:
        directory = Path('/proc') / child
        try:
            argv = (directory / 'cmdline').read_bytes().split(b'\x00')
            if key in (directory / 'environ').read_bytes().split(b'\x00') and any(
                    argument.startswith(b'from multiprocessing.spawn import spawn_main') for argument in argv):
                candidates.append(int(child))
        except FileNotFoundError:
            continue
    if len(candidates) != 1:
        raise RuntimeError('expected exactly one owned planning worker')
    pid = candidates[0]
    fd = os.pidfd_open(pid)
    try:
        if str(pid) not in (parent / 'task' / str(framework_pid) / 'children').read_text().split():
            raise RuntimeError('planning worker ownership changed before injection')
        signal.pidfd_send_signal(fd, signal.SIGSTOP)
    finally:
        os.close(fd)
    return pid


def execute(node, client, cases, report, observe_map=False, framework_pid=None):
    command = (0., 0., 0.)
    moving_since_ns = None
    graph = {name for name, _ in node.get_node_names_and_namespaces()}
    forbidden = {'bt_navigator', 'planner_server', 'controller_server', 'smoother_server',
                 'behavior_server', 'lifecycle_manager_navigation'}
    report['graph_nodes'] = sorted(graph)
    if graph & forbidden:
        raise RuntimeError('competing Nav2 runtime detected')

    def on_command(msg):
        nonlocal command, moving_since_ns
        command = msg.linear.x, msg.linear.y, msg.angular.z
        if math.hypot(*command[:2]) >= .11:
            if moving_since_ns is None:
                moving_since_ns = sim_ns()
        else:
            moving_since_ns = None

    candidate = None

    def on_candidate(msg):
        nonlocal candidate
        candidate = msg.data

    node.create_subscription(Twist, '/sim/actuator_cmd_vel', on_command, qos_profile_sensor_data)
    node.create_subscription(String, '/sim/control_status', on_candidate, 10)

    projection = {'samples': 0, 'invalid': 0, 'latest_ns': 0}

    def on_projection(msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        counts = {int(value): msg.data.count(value) for value in (-1, 0, 50, 100)}
        if (msg.header.frame_id != 'camera_init' or msg.info.resolution <= 0
                or msg.info.width * msg.info.height != sum(counts.values())
                or not counts[0] or stamp <= projection['latest_ns']):
            projection['invalid'] += 1
            return
        projection.update(samples=projection['samples'] + 1, latest_ns=stamp,
                          resolution=msg.info.resolution, width=msg.info.width,
                          height=msg.info.height, cells=counts)

    if observe_map:
        report['rog_map_projection'] = projection
        node.create_subscription(OccupancyGrid, '/algorithm_sim/rog_projection',
                                 on_projection, qos_profile_sensor_data)

    def sim_ns():
        return node.get_clock().now().nanoseconds

    def wait(predicate, wall_s):
        deadline = time.monotonic() + wall_s
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate():
                return
        raise TimeoutError('trial event deadline exceeded')

    wait(lambda: sim_ns() > 0 and candidate == 'disabled', 10.)
    if observe_map:
        wait(lambda: projection['samples'] >= 2, 12.)
        projection['first_verified_ns'] = projection['latest_ns']
    for item in cases:
        x, y, yaw = map(float, item['target'])
        expected = item['expect']
        row = dict(item)
        report['cases'].append(row)
        obstacle = item.get('obstacle')
        if obstacle:
            if not observe_map:
                raise ValueError('obstacle fixture requires live map observation')
            row['spawn_ack'] = fixture_command(obstacle, True)
            row['spawn_ns'] = sim_ns()
            settle = round(obstacle['observe_before_goal_s'] * 1e9)
            wait(lambda: sim_ns() - row['spawn_ns'] >= settle, 20.)
        row['start_ns'] = sim_ns()
        goal = TaskGoal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.)
        future = client.send_goal_async(goal)
        wait(future.done, 5.)
        handle = future.result()
        row['accepted'] = handle.accepted
        if not handle.accepted:
            row.update(status='rejected', terminal_ns=sim_ns(), end_ns=sim_ns())
            if expected != 'rejected':
                break
            continue
        row['task_id'] = handle.goal_id
        result = handle.get_result_async()
        fault = row.get('fault')
        replan = node.create_client(Trigger, '/algorithm_sim/replan') if fault == 'planner_timeout' else None
        if replan and not replan.wait_for_service(timeout_sec=2.):
            raise RuntimeError('replacement service unavailable')
        if expected == 'canceled' or fault:
            wait(lambda: result.done() or (moving_since_ns is not None and
                         sim_ns() - moving_since_ns >= 550_000_000), 30.)
            if not result.done():
                row['cancel_request_ns'] = sim_ns()
                row['cancel_request_wall_s'] = time.monotonic()
                row['pre_cancel_command'] = command
                if fault == 'pointlio_exit':
                    row['fault_process'] = exit_owned_pointlio()
                elif fault == 'clock_pause':
                    row['pause_ack'] = pause_world(True)
                    try:
                        pause_start = time.monotonic()
                        row['pause_start_wall_s'] = pause_start
                        row['pause_start_ns'] = sim_ns()
                        while time.monotonic() - pause_start < .85:
                            rclpy.spin_once(node, timeout_sec=.025)
                        row['pause_end_ns'] = sim_ns()
                        row['pause_end_wall_s'] = time.monotonic()
                        row['terminal_during_pause'] = result.done()
                    finally:
                        row['resume_ack'] = pause_world(False)
                        row['resume_wall_s'] = time.monotonic()
                        row['resume_sim_ns'] = sim_ns()
                elif fault == 'planner_timeout':
                    row['fault_process'] = pause_owned_planner(framework_pid)
                    refresh = replan.call_async(Trigger.Request())
                    wait(refresh.done, 3.)
                    row['refresh_ack'] = refresh.result().success is True
                    node.destroy_client(replan)
                elif fault:
                    raise ValueError('unknown fault injection')
                else:
                    cancel = handle.cancel_goal_async()
                    wait(cancel.done, 5.)
                    row['cancel_accepted'] = bool(cancel.result().goals_canceling)
        if crossing := row.get('crossing'):
            if not observe_map:
                raise ValueError('crossing fixture requires live map observation')
            wait(lambda: result.done() or (moving_since_ns is not None and
                         sim_ns() - moving_since_ns >= 550_000_000), 30.)
            if not result.done():
                row['crossing_request_ns'] = sim_ns()
                row['crossing_spawn_ack'] = fixture_command(crossing, True)
                row['crossing_spawn_ns'] = sim_ns()
                duration_ns = round(crossing['distance_m'] / crossing['speed_m_s'] * 1e9)
                wait(lambda: sim_ns() - row['crossing_spawn_ns'] >= duration_ns, 40.)
                row['crossing_remove_request_ns'] = sim_ns()
                row['crossing_remove_ack'] = fixture_command(crossing, False)
                row['crossing_remove_ns'] = sim_ns()
        if obstacle:
            hold = round(obstacle['hold_before_release_s'] * 1e9)
            wait(lambda: result.done() or sim_ns() - row['start_ns'] >= hold, 25.)
            row['terminated_before_release'] = result.done()
            row['release_request_ns'] = sim_ns()
            row['release_ack'] = fixture_command(obstacle, False)
            row['release_ns'] = sim_ns()
        try:
            wait(result.done, 100.)
        except TimeoutError:
            row['result_wait_timed_out'] = True
            cancel = handle.cancel_goal_async()
            wait(cancel.done, 5.)
            row['timeout_cancel_accepted'] = bool(cancel.result().goals_canceling)
            wait(result.done, 5.)
        row['terminal_ns'] = sim_ns()
        row['status'] = {
            TERMINAL['SUCCEEDED']: 'succeeded',
            TERMINAL['CANCELED']: 'canceled',
            TERMINAL['FAILED']: 'aborted',
        }.get(result.result().status, 'unknown')
        wait(lambda: sim_ns() - row['terminal_ns'] >= 3_300_000_000, 40.)
        row['end_ns'] = sim_ns()
        print(json.dumps(row), flush=True)
        if row['status'] != expected or row.get('result_wait_timed_out'):
            break


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('cases', type=Path)
    cli.add_argument('output', type=Path)
    cli.add_argument('--observe-map', action='store_true')
    cli.add_argument('--framework-pid', type=int)
    args = cli.parse_args()
    cases = json.loads(args.cases.read_text())['cases']
    report = {'cases': [], 'error': None}
    rclpy.init()
    node = Node('ds_sim_algorithm_trial', parameter_overrides=[Parameter('use_sim_time', value=True)])
    client = TaskClient(node)
    try:
        if not client.wait_for_server(timeout_sec=10.):
            raise TimeoutError('framework task interface unavailable')
        execute(node, client, cases, report, args.observe_map, args.framework_pid)
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        with args.output.open('x') as stream:
            json.dump(report, stream, indent=2)
        client.destroy()
        node.destroy_node()
        rclpy.try_shutdown()
    return int(report['error'] is not None
               or len(report['cases']) != len(cases)
               or any(row['status'] != row['expect'] for row in report['cases']))


if __name__ == '__main__':
    raise SystemExit(main())

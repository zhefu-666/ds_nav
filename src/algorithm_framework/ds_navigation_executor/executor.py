"""Standalone simulator navigation host with one task interface and one command outlet."""
import argparse
import base64
from dataclasses import dataclass
import json
import math
import multiprocessing
import os
from pathlib import Path
import re
import signal
import time

import numpy as np

from geometry_msgs.msg import Twist
from PIL import Image
import yaml
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from scipy.spatial.transform import Rotation
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from contracts import Request, State, Trajectory, angle_error, body_velocity
from plugins import Profile, plan_process
from task_protocol import CANCEL, GOAL, STATUS, cancel_service
from live_projection import LiveProjection, Projection, trajectory_clear


ZERO = (0., 0., 0.)
TICK = .05
BUDGET = .08
HEALTH_WALL = .5
# Internal goal acceptance is intentionally tighter than the external 0.15 m / 2.5° gate.
XY_TOLERANCE = .075
YAW_TOLERANCE = math.radians(1.5)
YAW_CORRECTION_STOP = math.radians(.7)
REPLAN_GRACE = .2
TERMINAL_YAW_BREAKAWAY = .11
STOP_CONFIRMATION_LIMIT_NS = 1_000_000_000


def yaw(q):
    return math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))


@dataclass
class Task:
    identifier: str
    target: tuple
    deadline: float
    cancel_service: object
    cancel_requested: bool = False
    phase: str = 'PLANNING'
    settled_at_ns: int = 0
    trajectory: Trajectory | None = None
    checked_revision: str | None = None
    blocked_revision: str | None = None
    refresh_requested: bool = False
    replacement_deadline: float | None = None
    heading_correcting: bool = False
    terminal_brake_ns: int = 0


class IsolatedPlanner:
    def __init__(self, profile, library, version, cells=0):
        self.ctx = multiprocessing.get_context('spawn')
        self.shared_mask = self.ctx.RawArray('B', cells) if cells else None
        self.args = (str(profile.path), str(library), self.shared_mask)
        self.version = version
        self.ready = False
        self.process = None
        self.retired = []
        self.pending = None
        self.sequence = 0
        self.start()

    def start(self):
        self.endpoint, peer = self.ctx.Pipe()
        self.process = self.ctx.Process(target=plan_process, args=(peer, *self.args),
                                        daemon=True, name='ds_planning_worker')
        self.process.start()
        peer.close()
        self.ready = False
        self.started_at = time.monotonic()

    def recycle(self):
        self.endpoint.close()
        if self.process.is_alive():
            self.process.kill()
        self.retired.append(self.process)
        self.pending = None
        self.start()

    def submit(self, run_id, task, epoch, state, stamp_ns, started, overlay=None):
        self.sequence += 1
        revision = None
        if overlay is not None:
            np.frombuffer(self.shared_mask, dtype=np.uint8)[:] = overlay.safe.ravel()
            revision = overlay.revision
        request = Request(run_id, task.identifier, epoch, self.sequence,
                          self.version, state, task.target, stamp_ns, started + BUDGET,
                          map_revision=revision)
        self.endpoint.send(request)
        self.pending = request
        return request

    def poll(self, now):
        for process in self.retired[:]:
            if not process.is_alive():
                process.join()
                process.close()
                self.retired.remove(process)
        request = self.pending
        if request is not None and now >= request.deadline:
            self.recycle()
            return request, 'TIMEOUT', now, None
        if not self.process.is_alive():
            self.recycle()
            return request, 'WORKER_EXIT', now, None
        if now - self.started_at > 10 and not self.ready:
            self.recycle()
            return request, 'WORKER_UNREADY', now, None
        if not self.endpoint.poll():
            return None
        try:
            report = self.endpoint.recv()
        except (EOFError, OSError):
            self.recycle()
            return request, 'WORKER_EXIT', now, None
        if len(report) == 2:
            if report != ('ready', self.version):
                self.recycle()
                return request, 'MAP_VERSION_MISMATCH', now, None
            self.ready = True
            return None
        self.pending = None
        received = time.monotonic()
        if request is None or report[0] != request:
            return request, 'STALE_REQUEST', received, None
        if received >= request.deadline:
            return request, 'TIMEOUT', received, None
        return report

    def close(self):
        self.endpoint.close()
        for process in [self.process, *self.retired]:
            if process.is_alive():
                process.terminate()
            process.join(1)
            if process.is_alive():
                process.kill()
                process.join(1)
            process.close()


class Navigation(Node):
    def __init__(self, profile, library, trace, run_id, live_projection=False, publish_prior=False,
                 capture_overlay=False, predictive=False):
        super().__init__('ds_sim_navigation',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.profile, self.trace, self.run_id = profile, trace, run_id
        self.capture_overlay = capture_overlay
        self.grid = profile.grid()
        self.active_grid = self.grid
        self.live = LiveProjection(self.grid, profile.clearance, predictive) if live_projection else None
        self.map_revision = None
        self.controller = profile.plugin('controller', profile, library)
        self.height_pub = None
        if hasattr(self.controller, 'target_height'):
            self.height_pub = self.create_publisher(Float64, '/algorithm_sim/target_height', 1)
            self.height_phase = None
        self.epoch, self.task = 0, None
        self.accepted_ids = set()
        self.base, self.base_at = None, -math.inf
        self.health = {}
        self.mode, self.owned_auto = None, False
        self.clock_ns, self.clock_at = 0, -math.inf
        self.next_plan_at = 0.
        self.last_tick = None
        self.was_ready = False
        self.tf = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.tf, self)
        self.commands = self.create_publisher(Twist, '/sim/auto_cmd_vel', 10)
        self.modes = self.create_publisher(String, '/sim/control_mode', 10)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.readiness = self.create_publisher(Bool, '/algorithm_sim/ready', durable)
        if publish_prior:
            self.publish_prior_map(durable)
        if self.live:
            self.create_subscription(OccupancyGrid, '/algorithm_sim/rog_projection',
                                     self.receive_projection, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/sim/base_odom', self.receive_base, qos_profile_sensor_data)
        self.create_subscription(Bool, '/sim/localization_valid',
                                 lambda msg: self.receive_health('localization', msg.data), 10)
        self.create_subscription(Bool, '/sim/posture_ready',
                                 lambda msg: self.receive_health('posture', msg.data), 10)
        self.create_subscription(String, '/sim/control_status',
                                 lambda msg: self.receive_health('gate', msg.data), 10)
        self.create_subscription(String, '/sim/control_mode', self.receive_mode, 10)
        self.goal_status = self.create_publisher(String, STATUS, 32)
        self.create_subscription(String, GOAL, self.receive_goal, 10)
        self.create_service(Trigger, CANCEL, self.cancel_goal)
        self.create_service(Trigger, '/algorithm_sim/replan', self.request_replan)
        self.planner = IsolatedPlanner(profile, library, self.grid.version,
                                       self.grid.safe.size if self.live else 0)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(TICK, self.control, clock=self.steady_clock)
        self.create_timer(.01, self.planning_result, clock=self.steady_clock)
        self.record('profile', name=profile.data['name'], pipeline=profile.pipeline,
                    plugins=profile.data['plugins'], live_projection=live_projection)
        self.get_logger().info('FRAMEWORK_INITIALIZED')

    def publish_prior_map(self, qos):
        path = self.profile.map_path
        metadata = yaml.safe_load(path.read_text())
        if metadata['origin'][2] != 0 or metadata['negate'] != 0:
            raise ValueError('unsupported prior map encoding')
        with Image.open(path.parent / metadata['image']) as image:
            pixels = np.array(image, dtype=np.uint8)[::-1]
        occupied = np.where(pixels == 0, 100, np.where(pixels == 254, 0, -1))
        message = OccupancyGrid()
        message.header.frame_id = 'map'
        message.info.height, message.info.width = pixels.shape
        message.info.resolution = float(metadata['resolution'])
        message.info.origin.position.x = float(metadata['origin'][0])
        message.info.origin.position.y = float(metadata['origin'][1])
        message.info.origin.orientation.w = 1.
        message.data = occupied.astype(np.int8).ravel().tolist()
        self.prior_publisher = self.create_publisher(OccupancyGrid, '/map', qos)
        self.prior_publisher.publish(message)

    def record(self, kind, **data):
        self.trace.write(json.dumps(dict(kind=kind, wall_s=time.monotonic(),
                                         stamp_ns=self.get_clock().now().nanoseconds,
                                         epoch=self.epoch, run_id=self.run_id, **data),
                                    allow_nan=False) + '\n')

    def receive_health(self, name, value):
        self.health[name] = value, time.monotonic()
        stopping_gate_state = name == 'gate' and value not in (
            'active', 'disabled', 'command_timeout')
        if self.task is not None and (value is False or stopping_gate_state):
            self.finish('FAILED', name + '_invalid')

    def receive_base(self, msg):
        self.base, self.base_at = msg, time.monotonic()

    def receive_projection(self, msg):
        origin = msg.info.origin
        stamp = Time.from_msg(msg.header.stamp)
        if (msg.header.frame_id != 'camera_init' or stamp.nanoseconds <= 0
                or not 0 <= self.get_clock().now().nanoseconds - stamp.nanoseconds <= 500_000_000
                or abs(origin.orientation.w - 1.) > 1e-8
                or any(abs(v) > 1e-8 for v in (origin.orientation.x, origin.orientation.y,
                                               origin.orientation.z))):
            return
        try:
            tr = self.tf.lookup_transform('map', msg.header.frame_id, stamp).transform
        except TransformException:
            return
        self.live.feed(Projection(
            stamp.nanoseconds, time.monotonic(), msg.info.width, msg.info.height,
            msg.info.resolution, (origin.position.x, origin.position.y),
            (tr.translation.x, tr.translation.y), yaw(tr.rotation), bytes(msg.data)))

    def receive_mode(self, msg):
        if msg.data not in ('disabled', 'auto', 'manual', 'estop'):
            return
        self.mode = msg.data
        if self.mode != 'auto':
            self.owned_auto = False
        if self.task is not None and self.mode != 'auto':
            self.finish('FAILED', 'external_control_mode')

    def state(self):
        msg = self.base
        if msg is None or msg.child_frame_id != 'base_footprint':
            return None
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds <= 0 or not 0 <= self.clock_ns - stamp.nanoseconds <= 500_000_000:
            return None
        try:
            tr = self.tf.lookup_transform('map', msg.header.frame_id, stamp).transform
        except TransformException:
            return None
        q, pose, twist = tr.rotation, msg.pose.pose, msg.twist.twist
        orientation = pose.orientation
        try:
            map_from_estimate = Rotation.from_quat([q.x, q.y, q.z, q.w])
            estimate_from_body = Rotation.from_quat([
                orientation.x, orientation.y, orientation.z, orientation.w])
            map_from_body = map_from_estimate * estimate_from_body
        except ValueError:
            return None
        x, y, _ = map_from_estimate.apply([pose.position.x, pose.position.y, pose.position.z])
        vx, vy, _ = map_from_body.apply([twist.linear.x, twist.linear.y, twist.linear.z])
        _, _, omega = map_from_body.apply([twist.angular.x, twist.angular.y, twist.angular.z])
        direction = map_from_body.apply([1., 0., 0.])
        state = State(x + tr.translation.x, y + tr.translation.y,
                      math.atan2(direction[1], direction[0]), vx, vy, omega)
        return (state, stamp.nanoseconds) if all(map(math.isfinite, state)) else None

    def healthy(self, now):
        if (now - min(self.clock_at, self.base_at) > HEALTH_WALL
                or self.live and not self.live.valid(now)):
            return False
        localization, posture, gate = (self.health.get(key, (None, -math.inf))
                                       for key in ('localization', 'posture', 'gate'))
        return (localization[0] is True and posture[0] is True
                and gate[0] in ('active', 'disabled', 'command_timeout')
                and all(now - value[1] <= HEALTH_WALL for value in (localization, posture, gate)))

    def owns_graph(self):
        def names(topic):
            return [endpoint.node_name for endpoint in self.get_publishers_info_by_topic(topic)]
        if self.height_pub is not None:
            # A legacy posture publisher alone cannot acknowledge telescoping legs.
            legs = names('/sim/leg_height')
            if (len(legs) != 1 or names('/sim/posture_ready') != legs
                    or names('/algorithm_sim/target_height') != [self.get_name()]):
                return False
        return (names('/sim/auto_cmd_vel') == [self.get_name()]
                and names('/sim/actuator_cmd_vel') == ['sim_command_gate']
                and (not self.live or names('/algorithm_sim/rog_projection') == ['ds_sim_rog_map']))

    def send_status(self, identifier, status, reason):
        self.goal_status.publish(String(data=json.dumps(
            dict(goal_id=identifier, status=status, reason=reason))))

    def validate_goal(self, request):
        if request.get('frame_id') != 'map':
            raise ValueError('invalid_frame')
        if request.get('behavior_tree', '') != '':
            raise ValueError('unsupported_behavior_tree')
        position, orientation = request.get('position'), request.get('orientation')
        if (not isinstance(position, list) or len(position) != 3
                or not isinstance(orientation, list) or len(orientation) != 4
                or not all(type(v) in (float, int) for v in position + orientation)):
            raise ValueError('invalid_pose')
        if not all(map(math.isfinite, position + orientation)):
            raise ValueError('nonfinite_pose')
        x, y, z = map(float, position)
        qx, qy, qz, qw = map(float, orientation)
        if (abs(z) > .01 or abs(qx) > .001 or abs(qy) > .001
                or abs(qz*qz + qw*qw - 1.) > .001):
            raise ValueError('invalid_planar_pose')
        if not (self.healthy(time.monotonic()) and self.planner.ready and self.owns_graph()):
            raise ValueError('not_ready')
        if not self.grid.contains((x, y)):
            raise ValueError('outside_corridor')
        if self.mode in ('manual', 'estop') or (self.mode == 'auto' and not self.owned_auto):
            raise ValueError('control_mode_unavailable')
        return x, y, math.atan2(2. * (qw*qz + qx*qy), 1. - 2. * (qy*qy + qz*qz))

    def receive_goal(self, msg):
        identifier = ''
        try:
            request = json.loads(msg.data)
            if not isinstance(request, dict) or not isinstance(request.get('goal_id'), str):
                raise ValueError('missing_goal_id')
            identifier = request['goal_id']
            if not re.fullmatch(r'[a-zA-Z0-9_]{1,64}', identifier):
                raise ValueError('invalid_goal_id')
            if identifier in self.accepted_ids:
                raise ValueError('duplicate_goal_id')
            target = self.validate_goal(request)
        except (ValueError, OverflowError, RecursionError) as exc:
            self.send_status(identifier, 'REJECTED', str(exc))
            return

        def cancel_this_goal(request, response):
            return self.cancel_goal(request, response, identifier)

        scoped = self.create_service(Trigger, cancel_service(identifier), cancel_this_goal)
        if self.task is not None:
            self.finish('FAILED', 'preempted', keep_mode=True)
        self.epoch += 1
        self.task = Task(identifier, target, time.monotonic() + 240., scoped)
        self.accepted_ids.add(identifier)
        self.record('accepted', task=identifier, target=self.task.target)
        self.mode, self.owned_auto = 'auto', True
        self.modes.publish(String(data='auto'))
        self.send_status(identifier, 'ACCEPTED', 'accepted')

    def cancel_goal(self, _request, response, identifier=None):
        task = self.task
        if task is None or (identifier is not None and task.identifier != identifier):
            response.message = 'no_matching_active_goal'
            return response
        task.cancel_requested = True
        response.success = True
        response.message = task.identifier
        return response

    def publish(self, command=ZERO):
        if command is ZERO and hasattr(self.controller, 'reset_motion'):
            self.controller.reset_motion()
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, command)
        self.commands.publish(msg)

    def publish_height(self):
        height = float(self.controller.target_height)
        goal = float(getattr(self.controller, 'height_goal', height))
        if not math.isfinite(height) or not math.isfinite(goal):
            raise ValueError('invalid height command')
        self.height_pub.publish(Float64(data=height))
        phase = (goal, math.isclose(height, goal, abs_tol=1e-8))
        if phase != self.height_phase:
            self.record('height_transition', target_height_m=height, goal_m=goal,
                        reference_settled=phase[1])
            self.height_phase = phase

    def finish(self, status, reason, keep_mode=False):
        task, self.task = self.task, None
        if task is None:
            return
        self.epoch += 1
        self.publish()
        self.record('terminal', task=task.identifier, status=status, reason=reason)
        self.send_status(task.identifier, status, reason)
        self.destroy_service(task.cancel_service)
        if self.owned_auto and not keep_mode:
            self.owned_auto, self.mode = False, 'disabled'
            self.modes.publish(String(data='disabled'))

    def request_replan(self, _request, response):
        task = self.task
        if (task is None or task.trajectory is None or task.refresh_requested
                or task.cancel_requested or self.planner.pending is not None
                or not self.was_ready):
            response.message = 'no active trajectory available for replacement'
            return response
        task.refresh_requested = True
        response.success = True
        response.message = 'requested a replacement for this task'
        return response

    def submit_plan(self, task, state, state_ns, now):
        overlay = self.live.latest if self.live else None
        try:
            request = self.planner.submit(self.run_id, task, self.epoch, state, state_ns, now, overlay)
        except (EOFError, OSError) as exc:
            if task.trajectory is None:
                self.finish('FAILED', 'planner_connection_lost')
            else:
                self.replacement_failed(task, 'planner_connection_lost', now)
            self.record('planner_connection_lost', detail=str(exc))
            return
        self.next_plan_at = now + .1
        self.record('plan_submitted', request=request.request_id, deadline_s=request.deadline,
                    measured_state=tuple(state), measurement_ns=state_ns,
                    map_revision=request.map_revision, replaces=(
                        task.trajectory.trajectory_id if task.trajectory is not None else None))

    def replacement_failed(self, task, reason, failed_at):
        if task.replacement_deadline is None:
            task.replacement_deadline = failed_at + REPLAN_GRACE
        task.refresh_requested = True
        self.record('replacement_failed', task=task.identifier,
                    trajectory=task.trajectory.trajectory_id, reason=reason,
                    deadline_wall_s=task.replacement_deadline)

    def planning_result(self):
        now = time.monotonic()
        if self.task and self.task.replacement_deadline is not None and now >= self.task.replacement_deadline:
            self.finish('FAILED', 'replacement_grace_expired')
        report = self.planner.poll(now)
        if report is None:
            return
        request, status, completed, result = report
        if request is None:
            self.record('worker', status=status)
            return
        self.record('plan_result', request=request.request_id, status=status,
                    detail=result if isinstance(result, str) else None,
                    elapsed_s=completed - (request.deadline - BUDGET),
                    total_wall_s=time.monotonic() - (request.deadline - BUDGET))
        task = self.task
        if task is None or request.epoch != self.epoch or request.task_id != task.identifier:
            self.record('discarded', request=request.request_id, reason='stale_epoch')
            return
        if task.cancel_requested:
            self.finish('CANCELED', 'cancel_requested')
            return
        now = time.monotonic()
        if task.replacement_deadline is not None and now >= task.replacement_deadline:
            self.record('discarded', request=request.request_id, reason='replacement_grace_expired')
            self.finish('FAILED', 'replacement_grace_expired')
            return
        if status != 'SUCCESS':
            if task.trajectory is not None:
                self.replacement_failed(task, status, min(completed, request.deadline))
            elif self.live and status == 'NO_PATH':
                self.hold_for_clearance(request.map_revision, 'no_path_in_live_map')
            else:
                self.finish('FAILED', status)
            return
        measured = self.state()
        if measured is None or not self.healthy(time.monotonic()):
            self.finish('FAILED', 'no_state_at_plan_acceptance')
            return
        state, _ = measured
        if math.dist(state[:2], request.state[:2]) > .075 or abs(
                angle_error(state.yaw, request.state.yaw)) > .10:
            if task.trajectory is None:
                self.finish('FAILED', 'start_state_discontinuity')
            else:
                self.replacement_failed(task, 'start_state_discontinuity', now)
            return
        times, samples, reserve_used = result
        if (task.trajectory is not None and
                (math.dist(state[3:5], samples[0, 2:4]) > .06 or abs(state.omega - samples[0, 7]) > .08)):
            self.replacement_failed(task, 'replacement_velocity_discontinuity', now)
            return
        now_ns = self.get_clock().now().nanoseconds
        identifier = f'{request.task_id}-{request.request_id}'
        trajectory = Trajectory(request, identifier, now_ns, now_ns,
                                now_ns + round((times[-1] + 5.) * 1e9), times, samples)
        try:
            trajectory.validate()
        except ValueError:
            if task.trajectory is None:
                self.finish('FAILED', 'invalid_trajectory')
            else:
                self.replacement_failed(task, 'invalid_trajectory', now)
            return
        if self.live and not trajectory_clear(self.grid, self.active_grid.safe, samples[:, :2]):
            if task.trajectory is None:
                self.hold_for_clearance(self.map_revision, 'map_changed_before_acceptance')
            else:
                self.replacement_failed(task, 'map_changed_before_acceptance', now)
            return
        task.trajectory, task.phase = trajectory, 'EXECUTING'
        task.replacement_deadline = None
        task.refresh_requested = False
        task.heading_correcting = False
        task.terminal_brake_ns = 0
        task.checked_revision = self.map_revision
        self.record('trajectory_accepted', trajectory=identifier, task=task.identifier,
                    map_version=self.grid.version, map_revision=request.map_revision,
                    duration_s=times[-1], planning_reserve_used=reserve_used,
                    expires_ns=trajectory.expires_ns, samples=len(times),
                    start_ns=trajectory.start_ns, time_from_start=times.tolist(),
                    reference_pva=samples.tolist())

    def hold_for_clearance(self, revision, reason):
        self.task.trajectory = None
        self.task.phase = 'WAITING_FOR_CLEARANCE'
        self.task.blocked_revision = revision
        self.task.refresh_requested = False
        self.task.replacement_deadline = None
        self.task.settled_at_ns = 0
        self.publish()
        self.record('hold', task=self.task.identifier, reason=reason, map_revision=revision)

    def update_live_map(self):
        if not self.live:
            return
        self.live.poll()
        overlay = self.live.latest
        if overlay and overlay.revision != self.map_revision:
            self.active_grid = self.grid.with_mask(overlay.safe)
            self.map_revision = overlay.revision
            snapshot = {}
            if self.capture_overlay:
                packed = np.packbits(overlay.safe, axis=None).tobytes()
                snapshot['safe_mask_base64'] = base64.b64encode(packed).decode('ascii')
            self.record('map_update', revision=overlay.revision, occupied=overlay.occupied_cells,
                        observation_ns=overlay.stamp_ns, predicted_cells=overlay.predicted_cells, **snapshot)

    def control(self):
        now = time.monotonic()
        previous, self.last_tick = self.last_tick, now
        if previous is not None:
            self.record('tick', interval_s=now-previous)
        stamp = self.get_clock().now().nanoseconds
        if stamp < self.clock_ns:
            self.finish('FAILED', 'clock_rollback')
            self.clock_at = -math.inf
            if self.live:
                self.live.reset()
                self.active_grid, self.map_revision = self.grid, None
        elif stamp > self.clock_ns:
            self.clock_at = now
        self.clock_ns = stamp
        self.update_live_map()
        measured = self.state() if self.healthy(now) else None
        inputs_ready = measured is not None and self.owns_graph()
        ready = inputs_ready and self.planner.ready
        if ready and not self.was_ready:
            self.record('ready', map_version=self.grid.version)
            self.get_logger().info('FRAMEWORK_READY')
        if self.was_ready != ready:
            self.readiness.publish(Bool(data=ready))
        self.was_ready = ready
        task = self.task
        if task is None:
            return
        if task.cancel_requested:
            self.finish('CANCELED', 'cancel_requested')
            return
        if not inputs_ready or (not self.planner.ready and task.replacement_deadline is None):
            if self.live and self.live.predictive:
                self.record('input_failure', healthy=self.healthy(now), state_valid=measured is not None,
                            graph=self.owns_graph(), planner=self.planner.ready,
                            odom_age_ns=stamp-Time.from_msg(self.base.header.stamp).nanoseconds if self.base else None,
                            map_valid=self.live.valid(now))
            self.finish('FAILED', 'unhealthy_control_input')
            return
        if now >= task.deadline:
            self.finish('FAILED', 'task_timeout')
            return
        state, state_ns = measured
        trajectory = task.trajectory
        if trajectory is None:
            self.publish()
            if task.blocked_revision is not None and task.blocked_revision == self.map_revision:
                return
            if (self.planner.pending is None and now >= self.next_plan_at
                    and math.hypot(state.vx, state.vy) <= .06 and abs(state.omega) <= .08):
                self.submit_plan(task, state, state_ns, now)
            return
        expired = stamp > trajectory.expires_ns
        if expired and (not task.terminal_brake_ns or task.replacement_deadline is not None
                        or stamp > trajectory.expires_ns + STOP_CONFIRMATION_LIMIT_NS):
            self.finish('FAILED', 'expired_trajectory')
            return
        if not self.grid.contains(state[:2]):
            self.finish('FAILED', 'outside_corridor')
            return
        if task.replacement_deadline is not None:
            if now + TICK >= task.replacement_deadline:
                self.finish('FAILED', 'replacement_grace_expired')
                return
            reference = trajectory.reference(stamp, np.array([0.]))[0]
            if (math.dist(state[:2], reference[:2]) > .10 or
                    abs(angle_error(state.yaw, reference[2])) > .20):
                self.finish('FAILED', 'previous_trajectory_state_discontinuity')
                return
        if self.live and self.map_revision != task.checked_revision:
            phase = (stamp - trajectory.start_ns) / 1e9
            index = min(len(trajectory.times) - 1, np.searchsorted(trajectory.times, phase))
            remaining = trajectory.samples[index:, :2]
            if (not self.active_grid.line_clear(state[:2], remaining[0])
                    or not trajectory_clear(self.grid, self.active_grid.safe, remaining)):
                self.hold_for_clearance(self.map_revision, 'new_occupancy_on_remaining_trajectory')
                return
            task.checked_revision = self.map_revision
        final = stamp >= trajectory.start_ns + round(trajectory.times[-1]*1e9)
        position_close = math.dist(state[:2], task.target[:2]) <= XY_TOLERANCE
        heading_error = angle_error(task.target[2], state.yaw)
        if final and position_close and abs(heading_error) > YAW_TOLERANCE:
            task.heading_correcting = True
        # Once correcting, reach farther into the tolerance before braking.
        # Releasing at the first boundary crossing can let the rollers rebound out.
        stop_tolerance = YAW_CORRECTION_STOP if task.heading_correcting else YAW_TOLERANCE
        if final and position_close and abs(heading_error) <= stop_tolerance:
            task.heading_correcting = False
            # If expiry arrives while already braking, confirm rest with zero
            # commands only. The motion lease itself is never refreshed.
            task.terminal_brake_ns = task.terminal_brake_ns or stamp
            if getattr(self, 'height_pub', None) is not None and hasattr(self.controller, 'schedule'):
                self.controller.schedule(state, 0, stamp)
                self.publish_height()
            self.publish()
            if math.hypot(state.vx, state.vy) <= .025 and abs(state.omega) <= .04:
                task.settled_at_ns = task.settled_at_ns or stamp
                if stamp - task.settled_at_ns >= 500_000_000:
                    self.finish('SUCCEEDED', 'goal_and_estimated_stop')
            else:
                task.settled_at_ns = 0
            return
        if expired:
            self.finish('FAILED', 'expired_trajectory')
            return
        task.settled_at_ns = 0
        task.terminal_brake_ns = 0
        if (task.refresh_requested and self.planner.ready
                and self.planner.pending is None and now >= self.next_plan_at):
            task.refresh_requested = False
            self.submit_plan(task, state, state_ns, now)
        try:
            command = self.controller.compute(state, trajectory, stamp)
            if self.height_pub is not None:
                self.publish_height()
            if final and position_close:
                # Finish heading independently once the position requirement is met.
                # Tiny translation commands can consume roller traction without moving the base.
                rotation = command[2]
                if abs(state.omega) < .015:
                    # The lower floor could leave the rollers stationary until
                    # their integral built up, then overshoot in a brief burst.
                    rotation = math.copysign(max(abs(rotation), TERMINAL_YAW_BREAKAWAY), heading_error)
                command = (0., 0., rotation)
            # Reject commands moving farther into a blocked region of the frozen prior.
            if getattr(self.controller, 'nonholonomic', False):
                # Keep the guard in map coordinates and the actuator exactly lateral-free.
                if command[1] != 0.:
                    raise ValueError('non-holonomic lateral command')
                output = body_velocity(command, 0., self.profile.speed, self.profile.yaw_speed)
                ahead = (state.x + .25 * output[0] * math.cos(state.yaw),
                         state.y + .25 * output[0] * math.sin(state.yaw))
            else:
                ahead = state.x + .25 * command[0], state.y + .25 * command[1]
                output = body_velocity(command, state.yaw, self.profile.speed, self.profile.yaw_speed)
            if not self.active_grid.line_clear(state[:2], ahead):
                if self.live:
                    self.hold_for_clearance(self.map_revision, 'new_occupancy_in_command_horizon')
                else:
                    self.finish('FAILED', 'command_leaves_corridor')
                return
            self.publish(output)
        except ValueError as exc:
            self.finish('FAILED', str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--library', type=Path, required=True)
    parser.add_argument('--trace', type=Path, required=True)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--predict-motion', action='store_true')
    parser.add_argument('--live-projection', action='store_true')
    parser.add_argument('--publish-prior', action='store_true')
    parser.add_argument('--capture-overlay', action='store_true')
    args = parser.parse_args()
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if domain not in ('218', '219', '220', '221') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        parser.error('a loopback-only simulation DDS domain (218, 219, 220 or 221) is required')
    stopping = False

    def stop(_sig, _frame):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    with args.trace.open('x', buffering=1) as trace:
        node = Navigation(Profile(args.profile), args.library.resolve(), trace, args.run_id,
                          args.live_projection, args.publish_prior, args.capture_overlay, args.predict_motion)
        try:
            while not stopping and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.1)
        finally:
            node.finish('FAILED', 'executor_shutdown')
            node.planner.close()
            if node.live:
                node.live.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()

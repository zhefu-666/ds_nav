#!/usr/bin/env python3
"""Translate only gated simulation twists and absolute heights to joint setpoints."""
import math
from pathlib import Path
import signal
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
import yaml


def default_spec():
    source = Path(__file__).resolve().parents[4] / 'config/algorithm_framework/robots/wheel_legged_v1.yaml'
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('huananhu_sim_bridge')) / 'wheel_legged_v1.yaml'


class Drive:
    """Positive compression raises the wheel axles relative to the chassis."""

    def __init__(self, spec, *, motion_limits=(.3, .5, .3, .8)):
        self.spec = spec
        self.motion_limits = motion_limits
        self.stand = spec['stand_height_m']
        self.compression = self.target = None
        self.velocity = self.omega = 0.
        self.feedback = None
        self.feedback_at = self.command_at = -math.inf
        self.command = (0., 0.)

    def joints(self, names, positions, now):
        values = dict(zip(names, positions))
        pair = tuple(values.get(side + '_leg_joint', math.nan) for side in ('left', 'right'))
        travel = self.stand - self.spec['crouch_height_m']
        if not all(-.002 <= q <= travel + .002 for q in pair):
            self.feedback = None
            return
        self.feedback, self.feedback_at = pair, now
        if self.compression is None:
            self.compression = min(travel, max(0., sum(pair) / 2))
            if self.target is None:
                self.target = self.compression

    def height(self, value):
        if not math.isfinite(value):
            return
        self.target = self.stand - min(self.stand, max(self.spec['crouch_height_m'], value))

    def twist(self, vx, vy, omega, now):
        if not all(map(math.isfinite, (vx, vy, omega))):
            vx = omega = 0.
        self.command = (vx, omega)
        self.command_at = now
        if vx == omega == 0.:  # Latch even a single mode-change/stop tick.
            self.velocity = self.omega = 0.

    def step(self, now, dt):
        spec = self.spec
        dt = max(0., min(dt, .05))
        fresh = self.feedback is not None and now - self.feedback_at <= .20
        measured = None
        ready = False
        if fresh:
            measured = self.stand - sum(self.feedback) / 2
            # Compare feedback with the last issued setpoint, not the next one.
            ready = (abs(self.feedback[0] - self.feedback[1]) <= .01
                     and all(abs(q - self.compression) <= .02 for q in self.feedback))
            delta = spec['height_rate_m_s'] * dt
            # Slow the setpoint when the loaded slides lag. A stalled slide still trips at 20 mm.
            if abs(self.stand - measured - self.compression) > .008:
                delta *= .25
            self.compression += max(-delta, min(delta, self.target - self.compression))
        vx, omega = self.command
        if not ready or now - self.command_at > .15 or vx == omega == 0.:
            self.velocity = self.omega = 0.
            self.command = (0., 0.)
        else:
            speed, yaw, accel, alpha = self.motion_limits
            limit = min(speed, spec['max_vx'])
            if measured < self.stand - .01:
                limit *= spec['crouch_speed_scale']
            vx = max(-limit, min(limit, vx))
            yaw_limit = min(yaw, spec['max_omega'])
            omega = max(-yaw_limit, min(yaw_limit, omega))
            dv = min(accel, spec['max_ax']) * dt
            self.velocity += max(-dv, min(dv, vx - self.velocity))
            self.omega += max(-alpha * dt, min(alpha * dt, omega - self.omega))
        diff = self.omega * spec['wheel_track_m'] / 2
        wheels = tuple((self.velocity + offset) / spec['wheel_radius_m'] for offset in (-diff, diff))
        return wheels, self.compression, measured, ready


class WheelLeggedAdapter(Node):
    def __init__(self, *, motion_limits=(.3, .5, .3, .8)):
        super().__init__('sim_wheel_legged_adapter')
        path = self.declare_parameter('robot_spec', str(default_spec())).value
        self.drive = Drive(yaml.safe_load(Path(path).read_text()), motion_limits=motion_limits)
        self.wheels, self.legs = [], []
        for side in ('left', 'right'):
            prefix = '/wheel_legged/' + side
            self.wheels.append(self.create_publisher(Float64, prefix + '_wheel_velocity', 1))
            self.legs.append(self.create_publisher(Float64, prefix + '_leg_position', 1))
        self.height = self.create_publisher(Float64, '/sim/leg_height', 1)
        self.ready = self.create_publisher(Bool, '/sim/posture_ready', 1)
        self.create_subscription(Twist, '/sim/actuator_cmd_vel', self.on_twist, 1)
        self.create_subscription(Float64, '/algorithm_sim/target_height',
                                 lambda m: self.drive.height(m.data), 1)
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.drive.joints(m.name, m.position, time.monotonic()),
                                 qos_profile_sensor_data)
        self.last = self.get_clock().now().nanoseconds
        self.timer_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.02, self.tick, clock=self.timer_clock)

    def on_twist(self, msg):
        if msg.linear.y != 0.:
            self.get_logger().warning('Clamping lateral velocity to zero', throttle_duration_sec=2.)
        self.drive.twist(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic())

    def tick(self):
        stamp = self.get_clock().now().nanoseconds
        if stamp < self.last:
            self.drive.twist(0., 0., 0., time.monotonic())
        wheels, compression, height, ready = self.drive.step(time.monotonic(), (stamp - self.last) * 1e-9)
        self.last = stamp
        for pub, velocity in zip(self.wheels, wheels):
            pub.publish(Float64(data=velocity))
        if compression is not None:
            for pub in self.legs:
                pub.publish(Float64(data=compression))
        if height is not None:
            self.height.publish(Float64(data=height))
        self.ready.publish(Bool(data=ready))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = WheelLeggedAdapter()
    stopping = False

    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        for pub in node.wheels:
            pub.publish(Float64(data=0.))
        node.ready.publish(Bool(data=False))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

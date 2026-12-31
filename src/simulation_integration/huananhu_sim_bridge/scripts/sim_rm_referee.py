#!/usr/bin/env python3
"""Loopback-only RM simulator. Angles are chassis-relative radians; shots are planar."""
import argparse
from dataclasses import asdict
from functools import partial
import json
import math
import sys
from pathlib import Path

from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64, String


# Installed copies have rmul/ alongside this script. Direct source runs use the workspace.
if not (Path(__file__).parent / 'rmul/referee.py').is_file():
    sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from rmul.referee import (CAPTURE, MAP, ROBOTS, Match, Prior, Robot, aim_at, intercept,
                          plates, require_isolation)


class Referee(Node):
    def __init__(self, names=ROBOTS, prior=None):
        require_isolation()
        super().__init__('rm_referee')
        self.match = Match(names, prior)
        self.pending, self.seen, self.aimed = set(), {}, {}
        self.output = self.create_publisher(String, '/rm_referee/match_state', 10)
        self.states, self.joints = {}, {}
        for name in names:
            prefix = '/' + name + '/'
            self.states[name] = self.create_publisher(String, prefix + 'referee_state', 10)
            self.joints[name] = [self.create_publisher(Float64, prefix + 'gimbal_' + axis + '_position', 1)
                                 for axis in ('yaw', 'pitch')]
            self.create_subscription(Odometry, prefix + 'base_odom', partial(self.pose, name),
                                     qos_profile_sensor_data)
            self.create_subscription(Vector3, prefix + 'gimbal_cmd', partial(self.aim, name), 10)
            self.create_subscription(Bool, prefix + 'fire_cmd', partial(self.trigger, name), 10)
        self.create_timer(.05, self.tick)

    def pose(self, name, msg):
        position, quat = msg.pose.pose.position, msg.pose.pose.orientation
        values = (position.x, position.y, quat.x, quat.y, quat.z, quat.w)
        if (msg.header.frame_id != 'map' or not all(map(math.isfinite, values))
                or abs(math.hypot(*values[2:])-1) > .01):
            self.match.robots[name].pose = None
            return
        angle = math.atan2(2*(quat.w*quat.z + quat.x*quat.y), 1-2*(quat.y**2 + quat.z**2))
        self.match.robots[name].pose = (position.x, position.y, angle)
        self.seen[name] = self.match.time

    def aim(self, name, msg):
        if not (abs(msg.z) <= math.pi and abs(msg.y) <= .18):
            self.match.robots[name].yaw = None
            return
        self.match.robots[name].yaw = msg.z
        self.aimed[name] = self.match.time
        for publisher, value in zip(self.joints[name], (msg.z, msg.y)):
            publisher.publish(Float64(data=value))

    def trigger(self, name, msg):
        if msg.data:
            self.pending.add(name)

    def tick(self):
        for name, robot in self.match.robots.items():
            if self.match.time - self.seen.get(name, -1) > .3:
                robot.pose = None
            if self.match.time - self.aimed.get(name, -1) > .3:
                robot.yaw = None
        self.match.step(.05)
        events = [dict(shooter=name, **self.match.fire(name)) for name in sorted(self.pending)]
        self.pending.clear()
        states = {name: asdict(robot) for name, robot in self.match.robots.items()}
        for name, state in states.items():
            self.states[name].publish(String(data=json.dumps(state, allow_nan=False)))
        self.output.publish(String(data=json.dumps(dict(time=self.match.time, robots=states, events=events),
                                                   allow_nan=False)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robots', nargs='+', default=ROBOTS)
    parser.add_argument('--map', type=Path, default=MAP)
    args = parser.parse_args()
    require_isolation()
    rclpy.init(args=[])
    node = Referee(args.robots, Prior(args.map))
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

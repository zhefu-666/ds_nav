#!/usr/bin/env python3
"""Loopback-only RM simulator. Angles are chassis-relative radians; shots are planar."""
import argparse
from dataclasses import asdict, dataclass
from functools import partial
import json
import math
import os
from pathlib import Path
import re

from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float64, String
import yaml


ROBOTS = ('blue_1', 'red_1')
MAP = Path(__file__).resolve().parents[2] / 'huananhu_sim_bringup/maps/rmul_2027.yaml'
CAPTURE = (-4.65, -.55)


def require_isolation():
    if os.getenv('ROS_DOMAIN_ID') != '219' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('requires ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1')


class Prior:
    """Supercover ray on the native, uninflated prior. Unknown and outside block."""

    def __init__(self, path=MAP):
        path = Path(path)
        if path == MAP and not path.is_file():
            from ament_index_python.packages import get_package_share_directory
            path = Path(get_package_share_directory('huananhu_sim_bringup')) / 'maps/rmul_2027.yaml'
        spec = yaml.safe_load(path.read_text())
        if spec['origin'][2] != 0 or spec['resolution'] <= 0:
            raise ValueError('invalid arena map transform')
        self.origin = np.array(spec['origin'][:2])
        self.cell = spec['resolution']
        with Image.open(path.parent / spec['image']) as image:
            gray = np.asarray(image.convert('L'))[::-1] / 255.
        self.free = (gray if spec['negate'] else 1. - gray) < spec['free_thresh']

    def clear(self, start, end):
        points = (np.array([start, end]) - self.origin) / self.cell
        if not np.isfinite(points).all() or (points < 0).any() or (points >= self.free.shape[::-1]).any():
            return False
        steps = max(1, math.ceil(np.max(abs(points[1] - points[0])) * 2))
        cols, rows = np.floor(np.linspace(*points, steps + 1)).astype(int).T
        return bool(self.free[rows, cols].all() and self.free[rows[1:], cols[:-1]].all()
                    and self.free[rows[:-1], cols[1:]].all())


def plates(pose):
    x, y, yaw = pose
    for index, radius in enumerate((.16, .13, .16, .13)):
        angle = yaw + index * math.pi / 2
        normal = math.cos(angle), math.sin(angle)
        yield (x + radius * normal[0], y + radius * normal[1]), normal


def aim_at(pose, opponent):
    center = min((center for center, _ in plates(opponent)),
                 key=lambda point: math.dist(pose[:2], point))
    yaw = math.atan2(center[1] - pose[1], center[0] - pose[0]) - pose[2]
    return math.remainder(yaw, 2 * math.pi), center


def intercept(origin, direction, target):
    distances = []
    for center, normal in plates(target):
        incidence = sum(component * axis for component, axis in zip(direction, normal))
        if incidence >= -1e-9:
            continue
        offset = [point - start for point, start in zip(center, origin)]
        distance = sum(delta * axis for delta, axis in zip(offset, normal)) / incidence
        if 0 < distance <= 15 and math.dist(offset, [distance * axis for axis in direction]) <= .07:
            distances.append(distance)
    return min(distances, default=math.inf)


@dataclass
class Robot:
    hp: float = 400.
    heat: float = 0.
    cooling_rate: float = 12.
    ammo: int = 100
    hits: int = 0
    damage: float = 0.
    kills: int = 0
    alive: bool = True
    respawn_at: float = 0.
    zone_score: float = 0.
    score: float = 0.
    pose: tuple | None = None
    home: tuple | None = None
    yaw: float | None = None


class Match:
    def __init__(self, names=ROBOTS, prior=None):
        if len(set(names)) != len(names) or len(names) < 2 or not all(
                re.fullmatch('[A-Za-z][A-Za-z0-9_]*', name) for name in names):
            raise ValueError('distinct robot namespaces required')
        self.robots = {name: Robot() for name in sorted(names)}
        self.prior = prior if prior is not None else Prior()
        self.time = 0.

    def step(self, dt):
        if not math.isfinite(dt) or dt < 0:
            raise ValueError('invalid simulation interval')
        self.time += dt
        inside = []
        for robot in self.robots.values():
            robot.heat = max(0., robot.heat - dt * robot.cooling_rate)
            if not robot.alive and self.time >= robot.respawn_at:
                robot.alive, robot.hp, robot.heat, robot.respawn_at = True, 400., 0., 0.
                robot.ammo = 100
            if not robot.alive or robot.pose is None:
                continue
            if robot.home is None:
                robot.home = robot.pose[:2]
            if math.dist(robot.home, robot.pose[:2]) < .25:
                robot.hp = min(400., robot.hp + 20 * dt)
            if math.dist(CAPTURE, robot.pose[:2]) < .35:
                inside.append(robot)
        if len(inside) == 1:
            inside[0].zone_score += dt
            inside[0].score += dt

    def fire(self, name):
        shooter = self.robots[name]
        if not shooter.alive or shooter.pose is None or shooter.yaw is None:
            return dict(result='unavailable')
        if shooter.ammo <= 0 or shooter.heat + 10 > 100:
            return dict(result='empty' if shooter.ammo <= 0 else 'hot')
        shooter.ammo -= 1
        shooter.heat += 10
        origin = shooter.pose[:2]
        angle = shooter.pose[2] + shooter.yaw
        direction = math.cos(angle), math.sin(angle)
        distance, victim = min(((intercept(origin, direction, robot.pose), key)
                                for key, robot in self.robots.items()
                                if key != name and robot.alive and robot.pose is not None),
                               default=(math.inf, None))
        if not math.isfinite(distance):
            return dict(result='miss')
        impact = tuple(start + distance * axis for start, axis in zip(origin, direction))
        if not self.prior.clear(origin, impact):
            return dict(result='blocked', target=victim, impact=impact)
        target = self.robots[victim]
        damage = min(target.hp, 25.)
        target.hp -= damage
        shooter.damage += damage
        shooter.hits += 1
        shooter.score += damage
        if target.hp <= 0:
            target.alive, target.respawn_at = False, self.time + 5.
            shooter.kills += 1
        return dict(result='hit', target=victim, damage=damage, hp=target.hp, impact=impact)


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

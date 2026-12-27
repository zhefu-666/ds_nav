"""Headless match state shared with the ROS simulator referee."""
from dataclasses import dataclass
import math
import os
from pathlib import Path
import re

import numpy as np
from PIL import Image
import yaml


ROBOTS = ('blue_1', 'red_1')
MAP = Path(__file__).resolve().parents[1] / 'src/simulation_integration/huananhu_sim_bringup/maps/rmul_2027.yaml'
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

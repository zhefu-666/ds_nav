#!/usr/bin/env python3
"""Two simulator agents. No direct actuator or real-robot interfaces."""
from functools import partial
import json
import math
from pathlib import Path
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import Vector3
from std_msgs.msg import Bool, String

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/simulation_integration/huananhu_sim_bridge/scripts'))
from sim_rm_referee import ROBOTS, Prior, aim_at, require_isolation


SPAWNS = {'blue_1': (-4.65, 1.7, -math.pi/2), 'red_1': (-2.2, -1.45, math.pi)}
FLANK = {'blue_1': (-4.65, -.55, -math.pi/2), 'red_1': (-3.55, -1.45, math.pi)}
ENGAGE = {'blue_1': (-4.65, -.75, -math.pi/2), 'red_1': (-3.35, -1.45, math.pi)}


class Duel(Node):
    def __init__(self, prior=None, wall_probe=False):
        require_isolation()
        super().__init__('sim_arena_duel')
        self.prior = prior or Prior()
        self.wall_probe = wall_probe
        self.started = None
        self.ready, self.mode, self.current, self.last_fire = {}, {}, {}, {}
        self.goals, self.aim, self.fire = {}, {}, {}
        self.history = []
        self.active, self.completed = {}, {}
        self.retreating = set()
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in ROBOTS:
            prefix = '/' + name + '/'
            self.goals[name] = self.create_publisher(String, prefix + 'goal_pose', 10)
            self.aim[name] = self.create_publisher(Vector3, prefix + 'gimbal_cmd', 10)
            self.fire[name] = self.create_publisher(Bool, prefix + 'fire_cmd', 10)
            self.create_subscription(Bool, prefix + 'ready', lambda msg, key=name:
                                     self.ready.update({key: msg.data}), durable)
            self.create_subscription(String, prefix + 'control_mode', lambda msg, key=name:
                                     self.mode.update({key: msg.data}), 10)
            self.create_subscription(String, prefix + 'goal_status', partial(self.status, name), 32)
        self.create_subscription(String, '/rm_referee/match_state', self.update, 10)

    def status(self, name, msg):
        row = json.loads(msg.data)
        self.history.append(dict(robot=name, **row))
        if row['goal_id'] != self.active.get(name) or row['status'] == 'ACCEPTED':
            return
        self.active.pop(name)
        if row['status'] == 'SUCCEEDED':
            self.completed[name] = self.current[name]

    def navigate(self, name, tactic, target):
        if name in self.active and (tactic != 'retreat' or self.current[name] == tactic):
            return
        if name not in self.active and self.completed.get(name) == tactic:
            return
        identifier = f'{name}_{tactic}_{len(self.history)}'
        self.current[name], self.active[name] = tactic, identifier
        goal = dict(goal_id=identifier, frame_id='map', position=[*target[:2], 0.],
                    orientation=[0., 0., math.sin(target[2]/2), math.cos(target[2]/2)])
        self.history.append(dict(robot=name, tactic=tactic, **goal))
        self.goals[name].publish(String(data=json.dumps(goal)))

    def update(self, msg):
        frame = json.loads(msg.data)
        robots, stamp = frame['robots'], frame['time']
        if not all(self.ready.get(name) and robots[name]['pose'] and self.goals[name].get_subscription_count()
                   for name in ROBOTS):
            return
        if self.started is None:
            self.started = stamp
        elapsed = stamp - self.started
        for name, enemy in zip(ROBOTS, reversed(ROBOTS)):
            own, other = robots[name], robots[enemy]
            if not own['alive'] or self.mode.get(name) in ('manual', 'estop'):
                continue
            yaw, center = aim_at(own['pose'], other['pose'])
            clear = self.prior.clear(own['pose'][:2], center)
            self.aim[name].publish(Vector3(z=yaw))
            if own['hp'] <= 100:
                self.retreating.add(name)
            elif own['hp'] >= 300:
                self.retreating.discard(name)
            if name in self.retreating:
                self.navigate(name, 'retreat', SPAWNS[name])
                continue
            if not other['alive']:
                self.navigate(name, 'patrol', FLANK[name])
                continue
            if name not in self.completed or not clear:
                self.navigate(name, 'flank', FLANK[name])
            else:
                self.navigate(name, 'engage', ENGAGE[name])
            probe = self.wall_probe and not clear and .2 < elapsed < .6 and name not in self.last_fire
            if (clear or probe) and stamp - self.last_fire.get(name, -10.) >= 1.55 and own['heat'] <= 90 and own['ammo']:
                self.fire[name].publish(Bool(data=True))
                self.last_fire[name] = stamp


if __name__ == '__main__':
    require_isolation()
    rclpy.init(args=[])
    node = Duel()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

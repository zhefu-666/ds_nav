#!/usr/bin/env python3
"""Parallel 1v1 environment. Actions are TacticalDecision objects, observations are vectors."""
import argparse
import math
from pathlib import Path

import numpy as np

from rmul.tactics import SPAWNS, lane_at, observe, policy_context, reward
from src.algorithm_framework.ds_navigation_executor.grid import Grid
from learning.decision_interface import ScriptedOrOnnxRlPolicy, TacticalDecision
from rmul.referee import MAP, ROBOTS, Match, Prior


class RmulRlEnv:
    possible_agents = ROBOTS

    def __init__(self, max_steps=1200, dt=.05):
        if not 0 < dt <= .25 or type(max_steps) is not int or max_steps < 1:
            raise ValueError('invalid horizon')
        self.dt, self.max_steps = dt, max_steps
        self.grid, self.prior = Grid(MAP, 5, .28), Prior(MAP)
        self.reset()

    def reset(self, seed=None, options=None):
        self.rng = np.random.default_rng(seed)
        self.agents = list(ROBOTS)
        self.match = Match(ROBOTS, self.prior)
        self.steps = 0
        self.height = dict.fromkeys(ROBOTS, .38)
        self.vel = dict.fromkeys(ROBOTS, (0., 0., 0.))
        for name, robot in self.match.robots.items():
            robot.pose = SPAWNS[name]
            robot.home = robot.pose[:2]
        return self._observe(), {name: {} for name in ROBOTS}

    def _observe(self):
        robots = self.match.robots
        self.observations = {
            name: observe(self.prior, vars(robots[name]), vars(robots[enemy]), self.vel[name],
                          self.height[name], 'rl_policy', 'F', self.match.time)
            for name, enemy in zip(ROBOTS, reversed(ROBOTS))}
        return {name: obs.to_vector() for name, obs in self.observations.items()}

    def _move(self, name, action):
        robot = self.match.robots[name]
        self.vel[name] = (0., 0., 0.)
        if not robot.alive:
            return
        x, y, yaw = robot.pose
        target = action.target_height_m or .38
        current = self.height[name]
        delta = .25 * self.dt
        lane = lane_at(robot.pose)
        if lane:
            target = min(target, lane['target_height_m'])
        height = self.height[name] = max(.20, min(.38, current + max(-delta, min(delta, target-current))))
        if action.intent == 'hold':
            return
        gx, gy, heading = action.goal_pose
        distance = math.hypot(gx-x, gy-y)
        desired = math.atan2(gy-y, gx-x) if distance > .01 else heading
        error = math.remainder(desired - yaw, math.tau)
        omega = max(-.5, min(.5, error/self.dt))
        speed = min(.09 if height < .37 else .20, distance/self.dt) if abs(error) < .25 and distance > .01 else 0.
        end = (x + speed*self.dt*math.cos(yaw), y + speed*self.dt*math.sin(yaw))
        roof = lane_at(end)
        if speed and ((roof and height > roof['target_height_m'] + .01)
                      or not self.grid.line_clear((x, y), end)
                      or any(math.dist(end, r.pose[:2]) < .56 for r in self.match.robots.values() if r is not robot)):
            end, speed = (x, y), 0.
        robot.pose = (*end, math.remainder(yaw + omega*self.dt, math.tau))
        self.vel[name] = (speed, 0., omega)

    def step(self, actions):
        if not self.agents:
            raise RuntimeError('reset after episode end')
        if set(actions) != set(ROBOTS) or not all(isinstance(a, TacticalDecision)
                and a.requested_profile in (None, 'F') for a in actions.values()):
            raise ValueError('expected one compatible decision per agent')
        before = {n: vars(r).copy() for n, r in self.match.robots.items()}
        for name in ROBOTS:
            self._move(name, actions[name])
        self.match.step(self.dt)
        infos = {}
        for name in ROBOTS:
            action = actions[name]
            self.match.robots[name].yaw = action.aim_yaw_rad
            infos[name] = dict(event=self.match.fire(name) if action.fire and before[name]['alive'] else None)
        rewards = {n: reward(before[n], vars(r), self.dt, self.height[n]) for n, r in self.match.robots.items()}
        self.steps += 1
        truncated = dict.fromkeys(ROBOTS, self.steps >= self.max_steps)
        if self.steps >= self.max_steps:
            self.agents = []
        return self._observe(), rewards, dict.fromkeys(ROBOTS, False), truncated, infos

    def export_policy(self, path, policy):
        """Export the caller's current weights, including any training updates."""
        policy.export_json(path)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--export', required=True, type=Path)
    parser.add_argument('--steps', type=int, default=600)
    args = parser.parse_args()
    env = RmulRlEnv(args.steps)
    policies = {n: ScriptedOrOnnxRlPolicy(**policy_context(n)) for n in ROBOTS}
    scores = dict.fromkeys(ROBOTS, 0.)
    while env.agents:
        _, rewards, _, _, _ = env.step({n: policies[n].act(env.observations[n]) for n in ROBOTS})
        for n in ROBOTS:
            scores[n] += rewards[n]
    env.export_policy(args.export, policies['blue_1'])
    print(scores)

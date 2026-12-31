"""Shared RMUL arena geometry, observation adapter and per-interval rewards."""
import math
from pathlib import Path

import yaml

from learning.decision_interface import TacticalObservation
from rmul.referee import aim_at


ROOT = Path(__file__).resolve().parents[1]
SPAWNS = {'blue_1': (-4.65, 1.7, -math.pi/2), 'red_1': (-2.2, -1.45, math.pi)}
FLANK = {'blue_1': (-4.65, -.55, -math.pi/2), 'red_1': (-3.55, -1.45, math.pi)}
ENGAGE = {'blue_1': (-4.65, -.75, -math.pi/2), 'red_1': (-3.35, -1.45, math.pi)}


LANES = yaml.safe_load((ROOT / 'config/algorithm_framework/profiles/f_wheel_legged_sim.yaml')
                       .read_text())['low_clearance_zones']


def lane_at(pose):
    return next((z for z in LANES if z['x_min'] <= pose[0] <= z['x_max']
                 and z['y_min'] <= pose[1] <= z['y_max']), None)


def policy_context(name):
    lane = LANES[0 if name.startswith('blue') else 1]
    exit_x = lane['x_max'] + .6 if name.startswith('blue') else lane['x_min'] - .6
    goals = dict(patrol=FLANK[name], flank=FLANK[name], engage=ENGAGE[name], retreat_heal=SPAWNS[name],
                 tunnel_cross=(exit_x, (lane['y_min'] + lane['y_max']) / 2, SPAWNS[name][2]))
    return dict(waypoints=goals, aim=lambda pose, target: aim_at(pose, target)[0])


def observe(prior, own, other, velocity, height, source, profile, elapsed):
    pose = own['pose']
    target = other['pose'] if other['alive'] else None
    if target and not prior.clear(pose[:2], aim_at(pose, target)[1]):
        target = None
    return TacticalObservation(pose, velocity, height, own['hp'], own['heat'], own['ammo'], target,
                               target is not None, (own['zone_score'], other['zone_score']),
                               source, profile, elapsed)


def reward(before, after, dt, height):
    damage = after['damage'] - before['damage']
    capture = after['zone_score'] - before['zone_score']
    survival = .01 * dt if after['alive'] else 0.
    lane = lane_at(after['pose']) if after['pose'] else None
    # Reward progress toward the opposing exit, never stationary crouching.
    progress = 0.
    if lane and height <= lane['target_height_m'] + .01 and before['pose']:
        progress = (after['pose'][0] - before['pose'][0]) * (1 if lane['x_min'] < 0 else -1)
    return damage / 25 + capture + survival + progress

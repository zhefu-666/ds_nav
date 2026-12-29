"""Simulation only. CAD reference poses and uncalibrated 17 mm projectile model."""
import json
import math
from functools import lru_cache

from rmul.field import RESOURCES, OBSTACLES, tunnel_layers


PROFILE = json.loads((RESOURCES/'config/tunnel_profile.json').read_text())
STAND = math.radians(81)
PARK = math.radians(37)
RATE = .45  # sim_posture_controller
# Assumptions, not referee specifications. SI units, still air.
DRAG = .5 * 1.225 * .47 * math.pi * (.017/2)**2 / .0032
GRAVITY = 9.81
SUBSTEPS = 5


@lru_cache(maxsize=1)
def cad_heights():
    """Sample the original four-bar forward kinematics once per process."""
    import numpy as np
    from src.simulation_integration.huananhu_sim_resources.scripts.kinematic_math import (
        joint_positions, forward_kinematics)
    cfg = json.loads((RESOURCES/'config/model.json').read_text())
    points = {k: np.asarray(v) for k,v in json.loads(
        (RESOURCES/'config/cad_support_vertices.json').read_text()).items()}
    values = []
    for i in range(65):
        r = i/64
        q = joint_positions(cfg, STAND*r, 0., PARK*r, PROFILE['aim_rad']*(1-r))
        frames = forward_kinematics(cfg, q)
        zs = [p @ frames[k][2,:3] + frames[k][2,3] for k,p in points.items()]
        values.append(float(max(z.max() for z in zs)-min(z.min() for z in zs)))
    return values


def height(u):
    t = max(0., min(64., u.fold_rad/STAND*64))
    i = min(63, int(t))
    h = cad_heights()
    return (h[i]+(h[i+1]-h[i])*(t-i)
            + .393*abs(math.sin(u.pitch_rad)) + .456*abs(math.sin(u.roll_rad)))


HEADROOM = tunnel_layers(1)[2]-tunnel_layers(1)[1]


def deck_collision(point):
    # Both 200 mm decks lack ramps. Use the same 594 mm chassis as Fortress.
    x,y = point
    if x > 0:
        x,y = -x,2-y
    return -3.797 < x < -1.203 and -.297 < y < 4.357


ROOFS = [bounds for bounds, roof in OBSTACLES if roof]


def approach(pose):
    x, y = pose[:2]
    return any(l-1.36 <= x <= r+1.36 and b-.15 <= y <= t+.15 for (l,r),(b,t),_ in ROOFS)


def clearance(pose, h):
    x,y,yaw = pose
    c,s = abs(math.cos(yaw)), abs(math.sin(yaw))
    dx,dy = .393*c+.456*s, .456*c+.393*s
    for (l,r),(b,t),(low,_) in ROOFS:
        if l-dx <= x <= r+dx and b-dy <= y <= t+dy:
            _, floor, ceiling, _ = tunnel_layers(1 if x < 0 else -1)
            return min(low, ceiling)-floor-h
    return None


def advance(p, v, dt):
    # Midpoint integration of gravity and quadratic aerodynamic drag.
    k = 1-.5*dt*DRAG*math.hypot(*v)
    m = (v[0]*k, v[1]*k, v[2]*k-.5*dt*GRAVITY)
    loss = dt*DRAG*math.hypot(*m)
    return (tuple(x+dt*w for x,w in zip(p,m)),
            (v[0]-loss*m[0], v[1]-loss*m[1], v[2]-loss*m[2]-dt*GRAVITY))

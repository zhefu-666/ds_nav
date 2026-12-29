"""Offline red_1 route experiment. Run python3 -B -m rmul.local_motion_demo OUTPUT."""
import argparse
import json
import math
from pathlib import Path

from rmul.arena import Arena, HZ, folding, passable, inside, SUPPLY

DT = 1 / HZ
GAP = .594  # Same centre spacing as Arena's all-sentry integration.


def advance(p, v, t):
    return (p[0]+v[0]*t, p[1]+v[1]*t)


def free(p, height):
    gap = folding.clearance((*p, 0.), height)
    return (passable(p, height) and (gap is None or gap > 0)
            and not folding.deck_collision(p) and not inside(p, SUPPLY['blue'], .22))


def select(p, command, obstacle, velocity, last, height, *, gap=GAP, tracks=()):
    """Sample constant velocities over 0.8 s. Return diagnostics for the viewer."""
    speed = math.hypot(*command)
    heading = math.atan2(command[1], command[0])
    target = advance(p, command, .8)
    options = []
    for angle in (0, 20, -20, 40, -40, 65, -65, 90, -90, None):
        theta = heading + math.radians(angle or 0)
        v = (speed*math.cos(theta), speed*math.sin(theta)) if angle is not None else (0., 0.)
        margin = math.inf
        for i in range(1, 17):
            t = i*DT
            q = advance(p, v, t)
            if not free(q, height):
                margin = -1.
                break
            if obstacle:
                margin = min(margin, math.dist(q, advance(obstacle, velocity, t))-gap)
            for _, center, vel, radius, _ in tracks:
                margin = min(margin, math.dist(q, advance(center, vel, t))-gap/2-radius)
        end = advance(p, v, .8)
        score = None
        if margin >= .06:
            score = -math.dist(end, target) - 2*max(0., .22-margin) - .08*math.dist(v, last)
        options.append((end, score, v))
    valid = [o for o in options if o[1] is not None]
    return (max(valid, key=lambda o:o[1])[2] if valid else (0., 0.)), options


def run(case, assisted):
    arena = Arena(all_sentry=True, match_speed=True)
    u = arena.game.units['red_1']
    p, goal = arena.paths[u.name][:2]
    lane_y = p[1]
    arena.index[u.name] = 1
    height = folding.height(u)
    last = (0., 0.)
    frames = []
    blocked = stopped = 0
    length = 0.
    minimum = math.inf
    for tick in range(10*HZ):
        if math.dist(p, goal) < .06:
            break
        u.pose = (*p, 0.)
        arena.game.tick = tick
        cmd = arena.drive(u, 'engage')[:2]
        velocity = (0., .7 if case == 'cross' else 0.)
        origin = (-3.2, -2.81 if case == 'cross' else lane_y)
        obs = None if case == 'empty' else advance(origin, velocity, tick*DT)
        v, options = select(p, cmd, obs, velocity, last, height) if assisted else (cmd, [])
        end = advance(p, v, DT)
        nxt = advance(obs, velocity, DT) if obs else None
        if not free(end, height) or (nxt and math.dist(end, nxt) < GAP):
            blocked += 1
            end = p
        if nxt:
            minimum = min(minimum, math.dist(end, nxt))
        stopped += end == p
        length += math.dist(p, end)
        frames.append([p, obs, advance(p, v, .8), options])
        p, last = end, v
    arrived = math.dist(p, goal) < .06
    frames.append([p, advance(origin, velocity, len(frames)*DT) if obs else None, p, []])
    return dict(frames=frames, arrived=arrived, seconds=(len(frames)-1)*DT,
                blocked=blocked, stopped=stopped*DT, length=round(length, 3),
                minimum=round(minimum, 3) if math.isfinite(minimum) else None)



if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    out = parser.parse_args().output
    out.mkdir(parents=True, exist_ok=False)
    data = {}
    for case in ('empty', 'cross', 'block'):
        data[case] = [run(case, mode) for mode in (False, True)]
        for result in data[case]:
            print(case, {k:v for k,v in result.items() if k != 'frames'})
    template = Path(__file__).with_suffix('.html').read_text()
    (out/'index.html').write_text(template.replace('/*DATA*/', json.dumps(data, allow_nan=False)))

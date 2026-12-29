"""Deterministic registered point-cloud fixtures. Never publish velocity commands."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from rmul.local_motion_demo import Arena, DT, GAP, advance, folding, select, free
from rmul.moving_tracks import Tracker, clusters


def traffic(case, t):
    cross = (-3.2, -2.81 + 0.7 * t)
    if case == 'cross':
        return [cross]
    if case == 'stop':
        return [(-3.2, min(-1.48, cross[1]))]
    if case == 'head_on':
        return [(-0.95 - 0.95 * t, -1.48)]
    if case == 'four':
        return [cross, (-2.15, 1.5 - 0.88 * t), (-4.45, -2.18 + 0.85 * t)]
    return []


def scan(positions):
    # Corners and edges of a 32 cm return, including a stationary background.
    return np.array(
        [
            (x + dx, y + dy, 0.2)
            for x, y in [*positions, (-1.0, 0.25)]
            for dx in np.linspace(-0.16, 0.16, 7)
            for dy in (-0.08, 0.0, 0.08)
        ]
    )


def crossing(case, assisted):
    a = Arena(all_sentry=True, match_speed=True)
    u = a.game.units['red_1']
    p, goal = a.paths[u.name][:2]
    a.index[u.name] = 1
    last = (0.0, 0.0)
    tracker = Tracker()
    trace = []
    stopped = 0
    closest = math.inf
    for tick in range(200):
        if math.dist(p, goal) < 0.06:
            break
        t = tick * DT
        u.pose = (*p, 0.0)
        a.game.tick = tick
        cmd = a.drive(u, 'engage')[:2]
        tracks = tracker.update(clusters(scan(traffic(case, t))), t)
        v = select(p, cmd, None, None, last, folding.height(u), tracks=tracks)[0] if assisted else cmd
        end = advance(p, v, DT)
        if not free(end, folding.height(u)):
            end = p
        stopped += end == p
        obs = traffic(case, t + DT)
        d = min((math.dist(end, o) for o in obs), default=math.inf)
        closest = min(closest, d)
        trace.append(dict(time=t + DT, position=end, obstacles=obs, tracks=len(tracks)))
        p, last = end, v
        if d < GAP:
            break
    return (
        dict(
            arrived=math.dist(p, goal) < 0.06,
            contact_proxy=closest < GAP,
            minimum_m=closest if math.isfinite(closest) else None,
            stopped_s=stopped * DT,
            seconds=len(trace) * DT,
        ),
        trace,
    )


def terrain():
    # 5 cm horizontal sampling. Evaluate adjacent supported surfaces, not column thickness.
    def classify(z):
        if not np.isfinite(z).all():
            return 'unknown'
        diff = np.diff(z)
        if np.min(diff) <= -0.05 + 1e-9:
            return 'drop'
        if np.max(diff) >= 0.05 - 1e-9:
            return 'step'
        return 'slope' if np.ptp(z) > 0.005 else 'flat'

    cases = {
        'flat': [0] * 7,
        'slope': np.arange(7) * 0.012,
        'step': [0, 0, 0.05, 0.05],
        'drop': [0.05, 0.05, 0, 0],
        'unknown': [0, np.nan, 0],
    }
    result = {name: classify(z) for name, z in cases.items()}
    gaps = []
    for (x, y, _) in folding.ROOFS:
        pose = (sum(x) / 2, sum(y) / 2, 0.0)
        heights = folding.cad_heights()
        gaps.append(
            dict(
                folded_m=folding.clearance(pose, heights[0]),
                standing_m=folding.clearance(pose, heights[-1]),
            )
        )
    return dict(profiles=result, tunnels=gaps)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    out = parser.parse_args().output
    out.mkdir(parents=True)
    report = {'terrain': terrain()}
    for case in ('empty', 'cross', 'head_on', 'stop', 'four'):
        report[case] = {}
        for mode in ('baseline', 'prediction'):
            report[case][mode], trace = crossing(case, mode == 'prediction')
            (out / f'{case}-{mode}.json').write_text(json.dumps(trace, allow_nan=False))
    (out / 'metrics.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    print(report)


if __name__ == '__main__':
    main()

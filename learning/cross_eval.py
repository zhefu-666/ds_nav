"""Paired, zero-shot actor transfer. Arena-1 owns its rules and physics throughout."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import hashlib
import importlib
import json
import math
from pathlib import Path
import sys

import numpy as np

from learning.team_env import evaluate_match
from rmul.conditions import DEFAULT_RACE, DEFAULT_REALISM
from rmul.rules_2027 import SLOTS, TEAMS, other
from rmul.team_policy import ACTIONS, FEATURES_V2, TeamPolicy

ROOT = Path(__file__).resolve().parents[1]
MODELS = {1: 2771, 3: 2731, 7: 2772}


def project(obs, duration, starts):
    """Map only team observations. Unavailable RMUL-specific features stay zero."""
    field = obs['arena']
    w, h = field['width'], field['height']
    side = 1 if obs['team'] == 'red' else -1
    own = {r['slot']: r for r in obs['robots'] if r['team'] == obs['team']}
    allies = [own[s] for s in SLOTS]
    health = [r['hp'] / r['max_hp'] for r in allies]
    rows = np.zeros((3, len(FEATURES_V2)))
    masks = []
    for i, (r, hp, row) in enumerate(zip(allies, health, rows)):
        row[i] = 1
        x, y = r['x'], r['y']
        angle = r['heading']
        home = math.dist((x, y), starts[obs['team']][str(r['slot'])]) < 1
        weak = hp < 0.25
        row[3:9] = (
            side * (2 * x / w - 1),
            side * (2 * y / h - 1),
            side * math.cos(angle),
            side * math.sin(angle),
            hp,
            r['heat'] / max(1, r['max_heat']),
        )
        row[9:12] = (min(1, r['ammo'] / (100 if i == 1 else 750)), weak, home)
        enemies = [e for e in obs['enemies'] if e['alive'] and e.get('targetable', True)]
        if enemies and r['alive']:
            e = min(enemies, key=lambda v: math.dist((x, y), (v['x'], v['y'])))
            row[14:17] = (1, side * (e['x'] - x) / w, side * (e['y'] - y) / h)
        row[17] = obs['remaining'] / duration
        if r['alive']:
            row[22:25] = health
            row[37:] = (1, 0, 0, 1, 1, r.get('powered', True), 1, 0)
        if not r['alive'] or not r.get('powered', True):
            masks.append((False, False, True, False))
        elif weak and not home:
            masks.append((False, False, False, True))
        else:
            masks.append((True, True, True, not home and (hp < 1 or not r['ammo'])))
    return rows, np.asarray(masks)


def commands(obs, orders, starts):
    from rmuc_arena import sdk

    field = obs['arena']
    cx, cy = field['width'] / 2, field['height'] / 2
    sign = 1 if obs['team'] == 'red' else -1
    result = {}
    for r in obs['robots']:
        if r['team'] != obs['team'] or not r['alive']:
            continue
        key = str(r['slot'])
        order = orders[r['slot']]
        enemy = sdk.nearest_enemy(r, obs)
        if order == 'retreat_heal':
            goal = starts[obs['team']][key]
        elif order == 'flank':
            goal = (cx, cy + sign * cy * 0.65)
        elif enemy:
            goal = (enemy['x'], enemy['y'])
        else:
            goal = (cx, cy)
        move = (0.0, 0.0) if order == 'hold' else sdk.navigate(r, goal, field)
        result[key] = sdk.action(
            move,
            aim=sdk.aim_at(r, enemy) if enemy else None,
            pitch=sdk.aim_pitch(r, enemy) if enemy else 0.04,
            fire=bool(enemy and sdk.ballistic_reachable(r, enemy)),
        )
        if key == '3' and not r['ammo'] and math.dist((r['x'], r['y']), starts[obs['team']][key]) < 1:
            result[key]['buy_ammo'] = dict(amount=100, remote=False)
    return result


def external(paths, seed, side, duration, replay):
    sys.path.insert(0, str(ROOT / 'Arena-1'))
    try:
        from rmuc_arena.env import ArenaEnv
        from rmuc_arena import sdk

        # Reused workers must not inherit rounded SDK lookup caches from the previous match.
        importlib.reload(sdk)
    finally:
        sys.path.pop(0)
    actors = {t: TeamPolicy.load(p) for t, p in zip((side, other(side)), paths)}
    lineups = {t: [dict(slot=s, model=MODELS[s]) for s in SLOTS] for t in TEAMS}
    counts = {t: Counter() for t in TEAMS}
    orders = {}
    with ArenaEnv(
        season='2027', lineups=lineups, duration=duration, action_repeat=2, record=bool(replay)
    ) as env:
        state = env.reset(seed)
        starts = {
            t: {str(r['slot']): (r['x'], r['y']) for r in obs['robots'] if r['team'] == t}
            for t, obs in state['observations'].items()
        }
        while not (state['terminated'] or state['truncated']):
            actions = {}
            for t, obs in state['observations'].items():
                if state['info']['tick'] % 20 == 0:
                    choices = actors[t].select(*project(obs, duration, starts))
                    orders[t] = {s: ACTIONS[i] for s, i in zip(SLOTS, choices)}
                    counts[t].update(orders[t].values())
                actions[t] = commands(obs, orders[t], starts)
            state = env.step(actions)
        info = state['info']
        if state['truncated'] or info['policy_errors']:
            raise RuntimeError(str(info['reason']))
        if replay:
            env.save_replay(replay)
        return dict(
            seed=seed,
            side=side,
            ticks=info['tick'],
            orders=counts,
            winner=info['winner'] or 'draw',
            reason=info['reason'],
            digest=info['digest'],
            engine=info['engine_hash'],
            rules=info['rules_hash'],
        )


def run(job):
    backend, paths, seed, side, duration, replay = job
    try:
        if backend == 'rmul':
            row = evaluate_match((*paths, seed, side, DEFAULT_REALISM, DEFAULT_RACE, None))
        else:
            row = external(paths, seed, side, duration, replay)
        if row['winner'] not in (*TEAMS, 'draw'):
            raise ValueError(f"unexpected winner {row['winner']}")
        return dict(backend=backend, **row)
    except Exception as exc:
        return dict(backend=backend, seed=seed, side=side, error=f'{type(exc).__name__}: {exc}')


def summarize(rows):
    summary = {}
    for backend in ('rmul', 'arena1'):
        games = [r for r in rows if r['backend'] == backend]
        failed = {r['seed'] for r in games if 'error' in r}
        valid = [r for r in games if r['seed'] not in failed]
        wins = sum(r['winner'] == r['side'] for r in valid)
        draws = sum(r['winner'] == 'draw' for r in valid)
        summary[backend] = dict(
            pairs=len(valid) // 2,
            excluded_seeds=sorted(failed),
            wins=wins,
            draws=draws,
            losses=len(valid) - wins - draws,
        )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('policy', 'opponent', 'output'):
        parser.add_argument('--' + key, type=Path, required=True)
    parser.add_argument('--seed', type=int, default=201)
    parser.add_argument('--pairs', type=int, default=1)
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--arena-duration', type=int, default=300)
    parser.add_argument('--replays', action='store_true')
    args = parser.parse_args()
    paths = (args.policy.resolve(), args.opponent.resolve())
    if (
        min(args.pairs, args.workers) < 1
        or not 1 <= args.arena_duration <= 420
        or not 0 <= args.seed <= 2 ** 31 - args.pairs
    ):
        parser.error('check workers, pairs, duration and seed range')
    if any(TeamPolicy.load(p).all_sentry for p in paths):
        parser.error('only dual_sentry actors have a slot mapping')
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    config = dict(
        actors=[dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in paths],
        arena_duration=args.arena_duration,
        models=MODELS,
        realism=DEFAULT_REALISM,
        race=DEFAULT_RACE,
        seed=args.seed,
        pairs=args.pairs,
        adapter='slot-proxy-v2',
    )
    (out / 'config.json').write_text(json.dumps(config, indent=2))
    jobs = [
        (b, paths, s, t, args.arena_duration, out / f'{s}-{t}.replay.json' if args.replays else None)
        for s in range(args.seed, args.seed + args.pairs)
        for b in ('arena1', 'rmul')
        for t in TEAMS
    ]
    rows = []
    with ProcessPoolExecutor(max_workers=min(args.workers, len(jobs))) as pool, (
        out / 'matches.jsonl'
    ).open('x') as log:
        for row in pool.map(run, jobs):
            print(json.dumps(row, allow_nan=False), file=log, flush=True)
            rows.append(row)
            if 'error' in row:
                print(row, file=sys.stderr)
    result = json.dumps(summarize(rows), indent=2)
    (out / 'summary.json').write_text(result)
    print(result)
    return int(any('error' in r for r in rows))


if __name__ == '__main__':
    raise SystemExit(main())

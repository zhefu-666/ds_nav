"""Six-agent training environment and paired policy evaluation."""
import json
from pathlib import Path

import numpy as np

from rmul.conditions import DEFAULT_RACE, DEFAULT_REALISM, add_environment_args, resolve_environment
from rmul.rules_2027 import TEAMS, other
# Re-export the original policy API for existing training and evaluation clients.
from rmul.team_policy import (ACTIONS, AGENTS, FEATURES, FEATURES_V2, PERIOD, VERSION,
                              VERSION_V2, VERSIONS, TeamPolicy, inputs)


class TeamEnv:
    """Fixed-order six-agent decisions with 20 referee ticks per action and variable terminal length."""
    def __init__(self, realism=DEFAULT_REALISM, rfid_height_mm=None, *, race=DEFAULT_RACE, all_sentry=False):
        self.all_sentry = all_sentry
        self.race = race
        self.realism = realism
        self.rfid_height_mm = rfid_height_mm

    def reset(self, seed):
        from rmul.arena import Arena
        self.arena = Arena(seed=seed, all_sentry=self.all_sentry, race=self.race, realism=self.realism, rfid_height_mm=self.rfid_height_mm)
        return self.observe()

    def observe(self):
        x, self.allowed = (np.concatenate(pair) for pair in zip(*(inputs(self.arena, t) for t in TEAMS)))
        return x, self.allowed.copy()

    def step(self, actions):
        a, g = self.arena, self.arena.game
        if g.winner:
            raise RuntimeError('reset after terminal state')
        actions = np.asarray(actions)
        if (actions.shape != (6,) or actions.dtype.kind not in 'iu'
                or np.any(actions < 0) or np.any(actions >= len(ACTIONS))):
            raise ValueError('expected one action per robot')
        if not self.allowed[np.arange(len(AGENTS)), actions].all():
            raise ValueError('action unavailable for the current role or state')
        a.orders = {n: ACTIONS[i] for n, i in zip(AGENTS, actions)}
        before = [g.totals(t) for t in TEAMS]
        for _ in range(PERIOD):
            a.step()
            if g.winner:
                break
        # Team reward is zero-sum. A kill shifts the control margin by ten points.
        delta = [(g.totals(t)[0]-old[0])/10 + (g.totals(t)[1]-old[1])/1000
                 for t, old in zip(TEAMS, before)]
        reward = delta[0]-delta[1] + 8*(int(g.winner == 'red')-int(g.winner == 'blue'))
        return self.observe(), np.repeat([reward, -reward], 3), g.winner is not None


def evaluate_match(job):
    """Deterministic deployment, with no PPO exploration or gradient updates."""
    from rmul.arena import Arena
    path, opponent, seed, side, realism, race, rfid_height_mm = job
    teams = {side: path}
    if opponent:
        teams[other(side)] = opponent
    arena = Arena(seed=seed, race=race, teams=teams, all_sentry=TeamPolicy.load(path).all_sentry, realism=realism, rfid_height_mm=rfid_height_mm)
    g = arena.game
    while not g.winner:
        arena.step()
    return dict(seed=seed, side=side, profile=arena.profile, ticks=g.tick, winner=g.winner, control=g.control,
                margin=g.control[side]-g.control[other(side)])


if __name__ == '__main__':
    import argparse
    from concurrent.futures import ProcessPoolExecutor
    import hashlib

    parser = argparse.ArgumentParser(description='Evaluate a six-robot team actor on both sides, headless.')
    parser.add_argument('--policy', required=True, type=Path)
    add_environment_args(parser)
    parser.add_argument('--opponent', type=Path, help='omit for scripted tactics')
    parser.add_argument('--seed', type=int, default=201, help='first paired match seed')
    parser.add_argument('--pairs', type=int, default=24)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--output', type=Path, required=True, help='new JSON file')
    args = parser.parse_args()
    resolve_environment(parser, args)
    if args.pairs < 1 or args.workers < 1 or args.output.exists():
        parser.error('expected positive pairs/workers and a fresh output file')
    hashes = {}
    for key, path in [('policy', args.policy), ('opponent', args.opponent)]:
        if path:
            TeamPolicy.load(path)
            hashes[key] = hashlib.sha256(path.read_bytes()).hexdigest()
    jobs = [(args.policy, args.opponent, seed, side, args.realism, args.race, args.rfid_height_mm)
            for seed in range(args.seed, args.seed+args.pairs) for side in TEAMS]
    with ProcessPoolExecutor(max_workers=min(args.workers, len(jobs))) as pool:
        rows = list(pool.map(evaluate_match, jobs))
    wins = sum(r['side'] == r['winner'] for r in rows)
    draws = sum(r['winner'] == 'draw' for r in rows)
    summary = dict(wins=wins, draws=draws, losses=len(rows)-wins-draws,
                   mean_margin=sum(r['margin'] for r in rows)/len(rows))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as out:
        json.dump(dict(realism=args.realism, race=args.race, rfid_height_mm=args.rfid_height_mm,
                       summary=summary, sha256=hashes, matches=rows), out, indent=2)
    print(json.dumps(summary))

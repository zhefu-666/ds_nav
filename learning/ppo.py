#!/usr/bin/env python3
"""CPU PPO self-play on F vs F duels or full RMUL team matches. Torch is training-only."""
import argparse
import json
import math
from pathlib import Path

from rmul.sentry_bt import STYLES, SentryTree

import numpy as np
import torch
from torch import nn
from torch.distributions import Categorical

from learning.duel_env import RmulRlEnv
from rmul.tactics import FLANK, policy_context
from learning.decision_interface import INTENTS, OBS_DIM, OUTPUT_DIM, ScriptedOrOnnxRlPolicy
from rmul.referee import ROBOTS
from rmul.conditions import DEFAULT_RACE, DEFAULT_REALISM, add_environment_args, resolve_environment


# Fold input scaling into the portable first layer for deployment.
SCALE = np.array([6, 6, np.pi, .2, .2, .5, .38, 400, 100, 100, 6, 6, np.pi,
                  1, 30, 30, 2, 5, 30])
GAMMA, LAMBDA = .999, .98


def network(width, inputs=OBS_DIM):
    return nn.Sequential(nn.Linear(inputs, 32), nn.Tanh(), nn.Linear(32, width)).double()


def portable(actor, side):
    policy = ScriptedOrOnnxRlPolicy(**policy_context(side))
    w, b, out, bias = (p.detach().numpy().copy() for p in actor.parameters())
    # Only intent is learned. Retain the existing gated trigger and zero aim residuals.
    padding = OUTPUT_DIM - len(INTENTS)
    policy.layers = [(w / SCALE, b), (np.pad(out, ((0, padding), (0, 0))),
                                     np.r_[bias, 1., 0., 0.])]
    return policy


def rollout(env, learner, opponent, rng, progress_weight):
    player, current = learner
    rival, frozen = opponent
    policies = {player: current, rival: frozen}
    observations, actions, rewards = [], [], []
    env.reset()
    robots = env.match.robots
    target = FLANK[player][:2]
    best = math.dist(robots[player].pose[:2], target)
    previous = 0.
    while env.agents:
        decisions = {}
        for name, policy in policies.items():
            obs = env.observations[name]
            logits = policy.logits(obs)[:len(INTENTS)]
            cumulative = np.exp(logits - logits.max()).cumsum()
            index = int(np.searchsorted(cumulative, rng.random() * cumulative[-1]))
            decisions[name] = policy._decision(obs, INTENTS[index])
            if name == player:
                observations.append(obs.to_vector())
                actions.append(index)
        env.step(decisions)
        margin = (robots[player].score - robots[rival].score) / 25.
        # Reward each metre only once, even if the robot reverses and returns.
        distance = min(best, math.dist(robots[player].pose[:2], target))
        rewards.append(margin - previous + progress_weight * (best - distance))
        best = distance
        previous = margin
    return observations, actions, rewards, previous * 25


def advantages(rewards, values):
    """One row per match. The final scoreboard settles the return, with no bootstrap."""
    result = np.zeros_like(values)
    following, running = 0., 0.
    for t in reversed(range(values.shape[1])):
        delta = rewards[:, t] + GAMMA * following - values[:, t]
        running = delta + GAMMA * LAMBDA * running
        result[:, t] = running
        following = values[:, t]
    return result


def update(actor, critic, optimizer, episodes):
    observations, actions, rewards, margins = map(np.asarray, zip(*episodes))
    x = torch.from_numpy(observations.reshape(-1, OBS_DIM) / SCALE)
    a = torch.from_numpy(actions.ravel())
    with torch.no_grad():
        values = critic(x).view(rewards.shape)
        gae = torch.from_numpy(advantages(rewards, values.numpy()))
        returns = (gae + values).flatten()
        adv = (gae.flatten() - gae.mean()) / (gae.std(unbiased=False) + 1e-8)
    stats = optimize(actor, critic, optimizer, x, a, returns, adv)
    return dict(mean_margin=float(margins.mean()), **stats)


def optimize(actor, critic, optimizer, x, a, returns, adv, masks=None):
    def distribution(idx):
        logits = actor(x[idx])
        if masks is not None:
            logits = logits.masked_fill(~masks[idx], -torch.inf)
        return Categorical(logits=logits)

    with torch.no_grad():
        old = distribution(slice(None)).log_prob(a)
    for _ in range(4):
        for idx in torch.randperm(len(a)).split(256):
            dist = distribution(idx)
            ratio = (dist.log_prob(a[idx]) - old[idx]).exp()
            objective = torch.minimum(ratio * adv[idx], ratio.clamp(.8, 1.2) * adv[idx])
            value_loss = (critic(x[idx]).flatten() - returns[idx]).square().mean()
            loss = -objective.mean() + .5 * value_loss - .005 * dist.entropy().mean()
            optimizer.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_([*actor.parameters(), *critic.parameters()], .5,
                                     error_if_nonfinite=True)
            optimizer.step()
    with torch.no_grad():
        policy = distribution(slice(None))
        return dict(entropy=float(policy.entropy().mean()),
                    sampled_kl=float((old - policy.log_prob(a)).mean()),
                    intent_counts=np.bincount(a.numpy(), minlength=actor[-1].out_features).tolist())


def train(directory, seed, rounds, matches, steps, progress_weight=0.):
    if not math.isfinite(progress_weight) or progress_weight < 0:
        raise ValueError('invalid progress weight')
    if rounds < 1 or steps < 1 or matches < 2 or matches % 2 or seed < 0:
        raise ValueError('expected positive rounds and steps, even matches and nonnegative seed')
    directory.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    env = RmulRlEnv(steps)
    actor, critic = network(len(INTENTS)), network(1)
    optimizer = torch.optim.Adam([*actor.parameters(), *critic.parameters()], lr=.001)
    config = dict(seed=seed, rounds=rounds, matches=matches, steps=steps, dt=env.dt,
                  torch=torch.__version__, numpy=np.__version__, intents=INTENTS,
                  reward='change in referee score margin / 25 + progress_weight * new flank progress (m)',
                  progress_weight=progress_weight)
    (directory / 'config.json').write_text(json.dumps(config, indent=2) + '\n')
    history = []
    with (directory / 'training.jsonl').open('x', buffering=1) as log:
        for iteration in range(rounds):
            # A frozen opponent is shared by each color-swapped pair.
            if iteration % 4 == 0:
                checkpoint = directory / f'actor_{iteration:03}.json'
                env.export_policy(checkpoint, portable(actor, ROBOTS[0]))
                history.append(checkpoint)
            episodes, opponents = [], []
            for _ in range(matches // 2):
                path = history[rng.integers(max(0, len(history) - 4), len(history))]
                opponents.append(path.name)
                for player, rival in zip(ROBOTS, reversed(ROBOTS)):
                    current = portable(actor, player)
                    frozen = ScriptedOrOnnxRlPolicy(path, **policy_context(rival))
                    episodes.append(rollout(env, (player, current), (rival, frozen), rng, progress_weight))
            stats = update(actor, critic, optimizer, episodes)
            print(json.dumps(dict(round=iteration + 1, opponents=opponents, **stats),
                             allow_nan=False), file=log)
            if (iteration + 1) % 4 == 0 or iteration + 1 == rounds:
                print(iteration + 1, stats, flush=True)
    env.export_policy(directory / 'policy.json', portable(actor, ROBOTS[0]))


def team_rollout(job):
    """One match. Sample one side against a frozen opponent and keep its three trajectories."""
    from learning.team_env import TeamEnv
    current, rival, side, seed, realism, controls, rfid_height_mm, race = job
    env = TeamEnv(realism, rfid_height_mm, race=race, all_sentry=current.all_sentry)
    x, masks = env.reset(seed)
    team = ('red', 'blue')[side]
    if controls:
        from rmul.control import Operator
        from rmul.rules_2027 import other
        env.arena.operator = Operator(controls, opponent=other(team))
    rng = np.random.default_rng(seed)
    rows = []
    mine = slice(3*side, 3*side+3)
    while True:
        actors = (current, rival) if side == 0 else (rival, current)
        actions = np.concatenate([actor.select(obs, mask, rng)
                                  for actor, obs, mask in zip(actors, np.split(x, 2), np.split(masks, 2))])
        following, reward, done = env.step(actions)
        rows.append((x[mine], masks[mine], actions[mine], reward[mine]))
        x, masks = following
        if done:
            break
    g = env.arena.game
    override_ticks = {}
    if controls:
        override_ticks = {n: c['script'] for n,c in env.arena.operator.counts.items() if c['script']}
        if any(n.startswith(team+'_') for n in override_ticks):
            raise RuntimeError('learner trajectory was overridden')
    return (tuple(np.stack(column) for column in zip(*rows)),
            dict(seed=seed, side=team, profile=env.arena.profile, override_ticks=override_ticks,
                 ticks=g.tick, winner=g.winner, control=g.control,
                 outcome=0 if g.winner == 'draw' else 1 if g.winner == team else -1))


def team_update(actor, critic, optimizer, matches):
    # Run the reverse scan independently for each role and each true terminal.
    batch = []
    with torch.no_grad():
        for (obs, masks, actions, rewards), _ in matches:
            x = torch.from_numpy(obs)
            values = critic(x).squeeze(-1)
            gae = torch.from_numpy(advantages(rewards.T, values.numpy().T).T)
            batch.append((x.flatten(0, 1), torch.from_numpy(masks).flatten(0, 1),
                          torch.from_numpy(actions).flatten(), (values+gae).flatten(), gae.flatten()))
    x, masks, actions, returns, adv = [torch.cat(column) for column in zip(*batch)]
    valid = masks.sum(1) > 1
    if valid.any():
        adv[valid] = (adv[valid] - adv[valid].mean()) / (adv[valid].std(unbiased=False)+1e-8)
    adv[~valid] = 0.
    stats = optimize(actor, critic, optimizer, x, actions, returns, adv, masks)
    stats['free_choices'] = int(valid.sum())
    stats['free_counts'] = np.bincount(actions[valid].numpy(), minlength=masks.shape[1]).tolist()
    return stats


def train_teams(directory, seed, rounds, matches, workers, realism=DEFAULT_REALISM,
                controls=None, rfid_height_mm=None, *, race=DEFAULT_RACE, sentry_bt=None, all_sentry=False):
    all_sentry = all_sentry or bool(sentry_bt)
    from concurrent.futures import ProcessPoolExecutor
    from learning.team_env import ACTIONS, FEATURES, FEATURES_V2, PERIOD, TeamPolicy
    from rmul.rules_2027 import END, HZ
    if rounds < 1 or matches < 2 or matches % 2 or seed < 0 or workers < 1:
        raise ValueError('expected positive rounds/workers, even matches and nonnegative seed')
    if controls:
        from rmul.control import Operator
        if not Operator(controls).events:
            raise ValueError('empty opponent recording')
    directory.mkdir(parents=True, exist_ok=False)
    if controls:
        recording = directory/'opponent_controls.json'
        recording.write_bytes(controls.read_bytes())
        controls = recording.resolve()
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    features = FEATURES if realism == 'ideal' else FEATURES_V2
    actor = network(len(ACTIONS), len(features))
    critic = network(1, len(features))
    optimizer = torch.optim.Adam([*actor.parameters(), *critic.parameters()], lr=.001)
    config = dict(arena='3v3', roster='all_sentry' if all_sentry else 'dual_sentry', sentry_bt=sentry_bt, seed=seed, rounds=rounds, matches=matches, workers=workers,
                  realism=realism, opponent_controls=controls.name if controls else None, rfid_height_mm=rfid_height_mm,
                  actions=ACTIONS, features=features, decision_ticks=PERIOD, ticks=END, hz=HZ,
                  gamma=GAMMA, gae_lambda=LAMBDA, race=race, torch=torch.__version__, numpy=np.__version__,
                  reward='delta control margin / 10 + delta damage margin / 1000 + 8 * outcome')
    (directory/'config.json').write_text(json.dumps(config, indent=2)+'\n')

    def snapshot():
        return TeamPolicy([p.detach().numpy().copy() for p in actor.parameters()], all_sentry=all_sentry)

    history = {}
    with ProcessPoolExecutor(max_workers=min(workers, matches)) as pool, (directory/'training.jsonl').open('x', buffering=1) as log:
        for iteration in range(rounds):
            current = snapshot()
            if iteration % 4 == 0:
                current.save(directory/f'actor_{iteration:03}.json')
                history[iteration] = current
            jobs, opponents = [], []
            for _ in range(matches//2):
                key = int(rng.choice(list(history)[-4:]))
                pair_seed = int(rng.integers(2**31))
                if sentry_bt:
                    key = (STYLES[(iteration*matches//2 + len(opponents)) % len(STYLES)]
                           if sentry_bt == 'mix' else sentry_bt)
                    rival = SentryTree(key)
                else:
                    rival = history[key]
                opponents.append(key)
                jobs.extend((current, rival, side, pair_seed, realism, controls, rfid_height_mm, race) for side in (0, 1))
            games = list(pool.map(team_rollout, jobs))
            stats = team_update(actor, critic, optimizer, games)
            row = dict(round=iteration+1, opponents=opponents, matches=[g for _, g in games], **stats)
            print(json.dumps(row, allow_nan=False), file=log)
            print(iteration+1, stats, flush=True)
    snapshot().save(directory/'policy.json')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=20261220)
    parser.add_argument('--rounds', type=int, default=64)
    parser.add_argument('--matches', type=int, default=8, help='even number per round')
    parser.add_argument('--arena', choices=('duel', '3v3'), default='duel')
    add_environment_args(parser)
    parser.add_argument('--all-sentry', action='store_true', help='use six folding sentries in 3v3 self-play')
    parser.add_argument('--sentry-bt', choices=(*STYLES, 'mix'), help='3v3 all-sentry BT opponent')
    parser.add_argument('--opponent-controls', type=Path, help='3v3 only, replay controls on the frozen side')
    parser.add_argument('--workers', type=int, default=4, help='parallel CPU matches in 3v3')
    parser.add_argument('--steps', type=int, help='duel only, default 520')
    parser.add_argument('--progress-weight', type=float, default=0., help='bonus per new metre toward flank')
    args = parser.parse_args()
    if (args.all_sentry or args.sentry_bt) and (args.arena != '3v3' or args.opponent_controls):
        parser.error('folding sentry training requires 3v3 without control replay')
    if args.arena == '3v3':
        resolve_environment(parser, args)
        if args.steps is not None or args.progress_weight:
            parser.error('3v3 uses full matches and referee rewards')
        train_teams(args.output, args.seed, args.rounds, args.matches, args.workers, args.realism,
                    args.opponent_controls, args.rfid_height_mm, race=args.race, sentry_bt=args.sentry_bt,
                    all_sentry=args.all_sentry)
    else:
        if (args.realism not in (None, 'ideal') or args.race is not None
                or args.opponent_controls or args.rfid_height_mm is not None):
            parser.error('realism, race, RFID and opponent controls require --arena 3v3')
        train(args.output, args.seed, args.rounds, args.matches,
              520 if args.steps is None else args.steps, args.progress_weight)

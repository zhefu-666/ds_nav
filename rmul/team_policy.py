"""Six-agent tactical interface for RMUL. No torch dependency in the arena."""
import json
import math
from pathlib import Path

import numpy as np

from rmul.conditions import EXTRA, team_fields
from rmul.rules_2027 import END, HZ, SLOTS, TEAMS, mirror

AGENTS = tuple(f'{team}_{slot}' for team in TEAMS for slot in SLOTS)
ACTIONS = ('engage', 'flank', 'hold', 'retreat_heal')
PERIOD = HZ
FEATURES = ('omni_sentry', 'infantry', 'wheel_sentry', 'x', 'y', 'cos', 'sin', 'hp', 'heat', 'ammo',
            'weak', 'home', 'returning', 'route', 'visible', 'dx', 'dy', 'remaining',
            'control', 'enemy_control', 'gold', 'damage_margin', 'hp1', 'hp3', 'hp7',
            'near_active', 'near_enemy', 'near_owner', 'near_here',
            'far_active', 'far_enemy', 'far_owner', 'far_here',
            'mid_active', 'mid_enemy', 'mid_owner', 'mid_here')
VERSION = 'rmul-dual-sentry-v1'
VERSION_V2 = 'rmul-dual-sentry-v2'
FEATURES_V2 = FEATURES + EXTRA
VERSIONS = {VERSION: FEATURES, VERSION_V2: FEATURES_V2}


def inputs(arena, team):
    """One row per role. The visible feature decays for remembered or relayed contacts."""
    g = arena.game
    allies = [g.units[f'{team}_{r}'] for r in SLOTS]
    conditions = arena.conditions
    current = team_fields(g, team) if not conditions else None
    zones = ('R', 'B', 'mid') if team == 'red' else ('B', 'R', 'mid')
    rows, masks = [], []
    for u in allies:
        pose, contact = arena.observation(u)
        x, y, yaw = mirror(pose, team)
        ex, ey = mirror(contact.pose[:2], team) if contact else (x, y)
        confidence = contact.confidence if conditions and contact else bool(contact)
        row = [*(u.slot == r for r in SLOTS), x/6, (y-1)/4, math.cos(yaw), math.sin(yaw),
               u.hp/u.max_hp, u.heat/u.capacity, u.ammo/{3:100, 7:750}[u.role],
               u.weak, 'home' in u.cards, u.name in arena.returning,
               arena.index[u.name]/(len(arena.paths[u.name])-1), confidence, (ex-x)/12, (ey-y)/8,
               1-g.tick/END]
        if conditions:
            fields = conditions.latest[u.name][1] if conditions.status(u.name, g.tick)['link'] else [0.]*16
        else:
            fields = current
        row.extend(fields[:7])
        for i,z in enumerate(zones):
            row.extend(fields[7+i*3:10+i*3])
            row.append(z in u.cards)
        if conditions:
            conditions.observe(u, g.tick, row)
        elif arena.extended:
            row.extend((True, 0., 0., True, 1., True, True, u.buffer/60))
        if not u.active_robot:
            row[14:17] = [False, 0., 0.]
            row[18:37] = [0.]*19
            if len(row)>37:
                row[37],row[40],row[42],row[43] = False,False,False,False
        rows.append(row)
        if not u.active_robot or g.tick < u.chassis_until:
            mask = (False, False, True, False)
        elif u.weak or (u.name in arena.returning and not (
                'home' in u.cards and u.hp == u.max_hp and u.ammo)):
            mask = (False, False, False, True)
        else:
            # Do not sample aliases before the common approach or stop under the low roof.
            final = arena.index[u.name] == len(arena.paths[u.name])-1
            mask = (True, final, final and not arena.lower(u),
                    'home' not in u.cards and (u.hp < u.max_hp or (u.role == 3 and u.ammo < 5)))
        masks.append(mask)
    return np.asarray(rows, dtype=float), np.asarray(masks, dtype=bool)


class TeamPolicy:
    """Shared decentralized categorical actor, portable for all three roles on either side."""
    def __init__(self, weights, *, all_sentry=False):
        self.all_sentry = all_sentry
        w, b, v, c = self.weights = tuple(np.asarray(t, dtype=float) for t in weights)
        if (b.ndim != 1 or not b.size or w.shape not in [(b.size,len(f)) for f in VERSIONS.values()]
                or v.shape != (len(ACTIONS), b.size) or c.shape != (len(ACTIONS),)
                or not all(np.isfinite(t).all() for t in self.weights)):
            raise ValueError('invalid 3V3 actor weights')
        self.version = next(k for k,f in VERSIONS.items() if len(f) == w.shape[1])

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        features = VERSIONS.get(data.get('version'))
        if (not features or data.get('period') != PERIOD
                or data.get('features') != list(features) or data.get('actions') != list(ACTIONS)):
            raise ValueError('expected a dual-sentry 3V3 policy, retrain old roster weights')
        roster = data.get('roster', 'dual_sentry')
        if roster not in ('dual_sentry', 'all_sentry'):
            raise ValueError('unknown policy roster')
        if roster == 'all_sentry' and data.get('chassis') != 'huananhu_fold_v1':
            raise ValueError('legacy all-sentry actor used wheel legs, retrain for folding chassis')
        model = cls(data['weights'], all_sentry=roster == 'all_sentry')
        if model.version != data['version']:
            raise ValueError('3V3 weight width disagrees with schema')
        return model

    def save(self, path):
        data = dict(version=self.version, period=PERIOD, features=VERSIONS[self.version], actions=ACTIONS,
                    weights=[w.tolist() for w in self.weights])
        if self.all_sentry:
            data['roster'] = 'all_sentry'
            data['chassis'] = 'huananhu_fold_v1'
        with Path(path).open('x') as f:
            json.dump(data, f, allow_nan=False)

    def select(self, x, mask, rng=None):
        w, b, v, c = self.weights
        logits = np.tanh(x[:, :w.shape[1]] @ w.T+b) @ v.T+c
        logits[~mask] = -np.inf
        if rng is not None:
            logits += rng.gumbel(size=logits.shape)
        return logits.argmax(axis=1)

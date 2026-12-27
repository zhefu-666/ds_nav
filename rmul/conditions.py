"""Seeded tactical observation and device disturbances, isolated from referee truth."""
import argparse
from collections import Counter
from functools import lru_cache
import math
from pathlib import Path
import random

import yaml

from rmul.rules_2027 import HZ, SLOTS, TEAMS, other

DEFAULT_REALISM = 'league'
DEFAULT_RACE = True
PROFILES = ('ideal', 'normal', 'stress', 'mixed', 'league', 'poor_link')
EXTRA = ('camera_ok', 'pose_sigma', 'comm_age', 'link_ok', 'traction', 'drive_ok', 'feed_ok', 'energy')


def add_environment_args(parser):
    """Shared 3v3 options. Resolve defaults after parsing duel and nominal modes."""
    parser.add_argument('--realism', choices=PROFILES, help='3v3 preset (default: league)')
    parser.add_argument('--race', action=argparse.BooleanOptionalAction,
                        help='3v3 wheel-leg race limits (default: enabled)')
    parser.add_argument('--rfid-height-mm', type=float, help='3v3 reader height, 0..100 mm (default: off)')


def resolve_environment(parser, args):
    if args.rfid_height_mm is not None and not 0 <= args.rfid_height_mm <= 100:
        parser.error('RFID height must be 0..100 mm')
    if args.realism is None:
        args.realism = DEFAULT_REALISM
    if args.race is None:
        args.race = DEFAULT_RACE and not getattr(args, 'nominal', False)


@lru_cache(maxsize=1)
def presets():
    path = Path(__file__).resolve().parents[1]/'config/algorithm_framework/simulation/rmul_realism.yaml'
    return yaml.safe_load(path.read_text())


def team_fields(g, team):
    """Only the team broadcast portion of the tactical observation."""
    enemy = other(team)
    allies = [g.units[f'{team}_{slot}'] for slot in SLOTS]
    margin = g.totals(team)[1]-g.totals(enemy)[1]
    values = [g.control[team]/600, g.control[enemy]/600, g.gold[team]/1200,
              margin/3000, *(v.hp/v.max_hp for v in allies)]
    zones = ('R', 'B', 'mid') if team == 'red' else ('B', 'R', 'mid')
    for z in zones:
        values.extend((team in g.present[z], enemy in g.present[z],
                       int(g.owner[z] == team)-int(g.owner[z] == enemy)))
    return values


class Conditions:
    def __init__(self, game, seed, profile):
        rng = random.Random(f'rmul-conditions-{seed}')
        self.profile = rng.choice(('normal','stress')) if profile == 'mixed' else profile
        self.cfg = presets()[self.profile]
        if any(k.startswith('rfid_') for k in self.cfg):
            game.configure_rfid(round(HZ / self.cfg.get('rfid_hz', HZ)), self.cfg.get('rfid_loss', 0.),
                                self.cfg.get('rfid_speed_gain', 0.), self.cfg.get('rfid_angle_gain', 0.), seed)
        self.rng = {n: random.Random(f'{seed}:{n}:link') for n in game.units}
        self.shot_rng = {n: random.Random(f'{seed}:{n}:shot') for n in game.units}
        self.traction = {n: rng.uniform(*self.cfg['traction']) for n in game.units}
        self.until = {n: dict.fromkeys(('drive','feed','link'), 0) for n in game.units}
        self.pending = {n: [] for n in game.units}
        self.latest = {n: (-HZ, [0.]*16) for n in game.units}
        self.counts = {n: Counter() for n in game.units}
        self.noise = {}
        self.stamps = {n: [-HZ]*3 for n in game.units}
        self.advance(game)

    def scatter(self, name, pitch, speed):
        rng = self.shot_rng[name]
        pitch = rng.gauss(pitch, self.cfg.get('pitch_sigma', 0.))
        # The nominal input is the upper bound for ordinary simulated shots.
        # Reflect the error instead of clipping half the samples to identical speeds.
        loss = abs(rng.gauss(0., self.cfg.get('speed_sigma', 0.)))
        return pitch, speed - loss

    def advance(self, g):
        """Update once per tick. Reading a policy input never resamples it."""
        t, cfg = g.tick, self.cfg
        if t % 2 == 0 or t*3//HZ != (t-1)*3//HZ:
            packets = {team: team_fields(g, team) for team in TEAMS}
        for n, u in g.units.items():
            rng, stats = self.rng[n], self.counts[n]
            if t % HZ == 0:
                for key, prob in cfg['fault_probability'].items():
                    if t >= self.until[n][key] and rng.random() < prob:
                        self.until[n][key] = t+rng.randint(*cfg['fault_ticks'])
                        stats[key+'_outages'] += 1
            if t % 2 == 0:
                self.noise[n] = (rng.random() >= cfg['frame_loss'],
                                 *(rng.gauss(0, cfg['pose_sigma_m']) for _ in range(4)))
                if not self.noise[n][0]:
                    stats['frames_lost'] += 1
            if u.offline or u.ejected or t < self.until[n]['link']:
                self.pending[n].clear()
                self.latest[n] = (-HZ, [0.]*16)
                continue
            pending = self.pending[n]
            if self.profile in ('league', 'poor_link'):
                # 0x0208 gold, 0x0003 score/HP and 0x0101 zone state update independently.
                channels = ((0,10),(1,3),(2,1))
            else:
                channels = ((0,10),)
            for channel,hz in channels:
                if t and t*hz//HZ == (t-1)*hz//HZ:
                    continue
                if rng.random() < cfg['packet_loss']:
                    stats['lost'] += 1
                    continue
                lag = (3 if rng.random() < .6 else 2) if self.profile=='league' else rng.randint(*cfg['delay_ticks'])
                pending.append((t+lag, t, channel, packets[u.team]))
            if pending:
                for due, stamp, channel, values in pending:
                    if due > t:
                        continue
                    if stamp <= self.stamps[n][channel]:
                        stats['out_of_order'] += 1
                        continue
                    self.stamps[n][channel] = stamp
                    if self.profile in ('league', 'poor_link'):
                        current = self.latest[n][1].copy()
                        if channel==0:
                            current[2] = values[2]
                        elif channel==1:
                            current[:2],current[3:7] = values[:2],values[3:7]
                        else:
                            current[7:] = values[7:]
                        self.latest[n] = max(self.stamps[n]), current
                    else:
                        self.latest[n] = stamp, values
                self.pending[n] = [p for p in pending if p[0] > t]

    def status(self, n, tick):
        until = self.until[n]
        age = tick-self.latest[n][0]
        return dict(link=tick >= until['link'] and age <= HZ//2, age_ticks=age,
                    camera=self.noise[n][0], drive=tick >= until['drive'], feed=tick >= until['feed'])

    def observe(self, u, tick, row, view):
        n = u.name
        state = self.status(n, tick)
        camera, x, y, dx, dy = self.noise[n]
        row[3] += x/6
        row[4] += y/4
        if not camera or not view or abs(view[1]) > math.radians(self.cfg['fov_deg']/2):
            row[14:17] = [False, 0., 0.]
        else:
            row[15] += (dx-x)/12
            row[16] += (dy-y)/8
        row.extend((camera, self.cfg['pose_sigma_m'], min(state['age_ticks']/HZ, 1.), state['link'],
                    self.traction[n], state['drive'], state['feed'], u.buffer/60))

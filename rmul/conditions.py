"""Seeded tactical observation and device disturbances, isolated from referee truth."""
import argparse
from collections import Counter, namedtuple
from functools import lru_cache
import math
from pathlib import Path
import random

import yaml

from rmul.rules_2027 import HZ, SLOTS, TEAMS, other

Contact = namedtuple('Contact', 'pose stamp confidence height', defaults=(None,))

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
        perception = self.cfg.get('role_perception', {})
        defaults = dict(pose_sigma_m=self.cfg['pose_sigma_m'], yaw_sigma_rad=0.,
                        range_sigma_m=0., camera_fov_deg=self.cfg['fov_deg'], memory_ticks=0)
        self.roles = {n: {**defaults, **perception.get('infantry' if u.role == 3 else 'sentry', {})}
                      for n, u in game.units.items()}
        share = perception.get('team_share', {})
        self.share_period_ticks = max(1, round(HZ/share['hz'])) if share.get('hz') else 0
        if all(u.all_sentry for u in game.units.values()):
            self.share_period_ticks = 0  # No inter-robot contact relay for sentries.
        self.grid = share.get('grid_m', .5)
        self.share_rng = {n: random.Random(f'{seed}:{n}:share') for n in game.units}
        self.sensor_rng = {n: random.Random(f'{seed}:{n}:camera') for n in game.units}
        self.memory = {n: {} for n in game.units}
        self.shared_enemies = {n: {} for n in game.units}
        self.share_queue = {n: [] for n in game.units}
        self.contacts = {}
        self.sample_tick = None
        self.noise = {}
        self.fixes = {}
        self.stamps = {n: [-HZ]*3 for n in game.units}
        self.advance(game)

    def pose(self, u):
        if u.name not in self.fixes:
            _, dx, dy, yaw, _ = self.noise[u.name]
            x, y, heading = u.pose
            self.fixes[u.name] = x+dx, y+dy, math.remainder(heading+yaw, math.tau)
        return self.fixes[u.name]

    def perceive(self, game, gimbal, visible):
        """Sample every camera together so policy read order cannot affect sharing."""
        t = game.tick
        self.sample_tick = t
        for n, u in game.units.items():
            cfg, tracks = self.roles[n], self.memory[n]
            if not u.active_robot:
                tracks.clear()
            elif self.noise[n][0] and gimbal[n] is not None and t >= u.blind_until:
                x, y, heading = self.pose(u)
                for v, height in visible(game, u, gimbal[n][0], math.radians(cfg['camera_fov_deg']/2)):
                    dx, dy = v.pose[0]-u.pose[0], v.pose[1]-u.pose[1]
                    angle = math.atan2(dy, dx) + heading-u.pose[2]
                    distance = max(0., self.sensor_rng[n].gauss(math.hypot(dx, dy), cfg['range_sigma_m']))
                    pose = (x+distance*math.cos(angle), y+distance*math.sin(angle),
                            math.remainder(v.pose[2]+heading-u.pose[2], math.tau))
                    tracks[v.name] = Contact(pose, t, 1., height)
            self._age(tracks, t, cfg['memory_ticks'])

        for n, u in game.units.items():
            shared, pending = self.shared_enemies[n], self.share_queue[n]
            if not u.active_robot or t < self.until[n]['link']:
                shared.clear()
                pending.clear()
            else:
                if self.share_period_ticks and t % self.share_period_ticks == 0:
                    rng = self.share_rng[n]
                    for m, ally in game.units.items():
                        if m == n or ally.team != u.team or t < self.until[m]['link']:
                            continue
                        if not self.memory[m] or rng.random() < self.cfg['packet_loss']:
                            continue
                        due = t + max(1, rng.randint(*self.cfg['delay_ticks']))
                        for key, track in self.memory[m].items():
                            xy = tuple(round(a/self.grid)*self.grid for a in track.pose[:2])
                            pending.append((due, key, Contact(xy, track.stamp, .5)))
                for due, key, track in pending:
                    if due <= t and (key not in shared or shared[key].stamp < track.stamp):
                        shared[key] = track
                self.share_queue[n] = [p for p in pending if p[0] > t]
                self._age(shared, t, self.roles[n]['memory_ticks'], .5)
            pose = self.pose(u)
            self.contacts[n] = max((*self.memory[n].values(), *shared.values()),
                                   key=lambda c: (c.stamp, c.confidence, -math.dist(pose[:2], c.pose[:2])),
                                   default=None)

    @staticmethod
    def _age(tracks, tick, ttl, weight=1.):
        for key, track in list(tracks.items()):
            age = tick-track.stamp
            if age > ttl:
                del tracks[key]
            elif age:
                tracks[key] = track._replace(confidence=weight*(1-age/(ttl+1)))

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
                # Omnidirectional localization at 10 Hz, with a slowly varying heading bias.
                self.fixes.pop(n, None)
                role = self.roles[n]
                camera = rng.random() >= cfg['frame_loss']
                dx, dy = (rng.gauss(0, role['pose_sigma_m']) for _ in range(2))
                sigma = role['yaw_sigma_rad']
                drift = .98*self.noise.get(n, (0.,)*5)[4] + rng.gauss(0, .1*sigma)
                self.noise[n] = camera, dx, dy, drift+rng.gauss(0, sigma), drift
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

    def observe(self, u, tick, row):
        n = u.name
        state = self.status(n, tick)
        row.extend((state['camera'], self.roles[n]['pose_sigma_m'], min(state['age_ticks']/HZ, 1.), state['link'],
                    self.traction[n], state['drive'], state['feed'], u.buffer/60))

"""Custom dual-sentry 3V3 using RMUL 2027 scoring. Simulation time in 50 ms ticks, map centre (0, 1)."""
from collections import Counter
from dataclasses import dataclass, field
import math
import random
import struct

TEAMS = ('red', 'blue')
# Simulation slots retain their topic and wire IDs. Slot 1 shares the sentry rules.
SLOTS = (1, 3, 7)
HZ = 20
END = 300 * HZ
# Figures 3-5, 3-6, 3-8 through 3-10. Rectangle centre and full dimensions in metres.
ZONES = {'R': (-2.5, 1.8, 1.2, 1.2), 'B': (2.5, .2, 1.2, 1.2), 'mid': (0., 1., 3., 3.)}
SUPPLY = {'red': (-4.75, 4., 2.5, 2.), 'blue': (4.75, -2., 2.5, 2.)}
EXIT = {'red': (-1.9125, 4.46, .825, .8), 'blue': (1.9125, -2.46, .825, .8)}
BENCH = {'red': (-5.625, 4.775, .75, .45), 'blue': (5.625, -2.775, .75, .45)}
# Table 3-2, 3-4 (default HP/cooling), 3-5.
# maximum HP, chassis watts, speed limit, heat capacity, cooling/s
SPECS = {3: (350, 75, 25., 88, 24), 7: (400, 100, 25., 260, 30)}
START = {1: (-5.5, 4.18, -math.pi/2), 3: (-4.55, 3.42, -math.pi/2), 7: (-4., 4.46, 0.)}


def inside(pose, rect, margin=0.):
    x, y, w, h = rect
    return abs(pose[0]-x) <= w/2 + margin and abs(pose[1]-y) <= h/2 + margin


def attitude_height_margin_m(pitch_rad, roll_rad):
    return 0.16 * abs(math.sin(pitch_rad)) + 0.13 * abs(math.sin(roll_rad))


def rfid_drop_probability(base_loss, speed_m_s=0.0, heading_offset_rad=0.0,
                          speed_gain=0.0, angle_gain=0.0):
    return max(0.0, min(0.95, base_loss + speed_gain * abs(speed_m_s)
                        + angle_gain * abs(math.sin(heading_offset_rad))))


def effective_rfid_height_mm(u, base_height_mm):
    if hasattr(u, "lg_reader_mm"):
        return u.lg_reader_mm
    if base_height_mm is None:
        return None
    if not u.wheel_legged or u.compression is None:
        return base_height_mm
    # Approximate reader travel linearly, keeping the folded head above ground.
    ratio = max(0.0, min(1.0, u.compression / 0.18))
    min_h = max(15.0, base_height_mm * 0.5)
    return base_height_mm + ratio * (min_h - base_height_mm)


def reads_card(pose, rect, height_mm):
    """Fig. 3-11 stagger. Centred lattice and spherical read range are simulator assumptions."""
    if not inside(pose, rect):
        return False
    if height_mm is None:
        return True
    x, y, w, h = rect
    dx, dy = (pose[0]-x)*1000, (pose[1]-y)*1000
    # Only two adjacent columns can be within the nominal 100 mm range.
    i = math.floor(dx/120)
    bench = BENCH['red'] if rect == SUPPLY['red'] else BENCH['blue'] if rect == SUPPLY['blue'] else None
    for col in (i, i+1):
        cx = 120*col
        if abs(cx)+46 > 500*w:
            continue
        offset = 70*(col%2)
        j = math.floor((dy-offset)/140)
        for cy in (140*j+offset, 140*(j+1)+offset):
            if abs(cy)+56 > 500*h or (bench and inside((x+cx/1000,y+cy/1000),bench)):
                continue
            if (dx-cx)**2 + (dy-cy)**2 + height_mm**2 <= 100**2+1e-8:
                return True
    return False


def mirror(pose, team):
    if team == 'red':
        return pose
    x, y, *angle = pose
    return (-x, 2-y, *(math.remainder(a+math.pi, math.tau) for a in angle))


def other(team):
    return 'blue' if team == 'red' else 'red'


@dataclass
class Unit:
    team: str
    slot: int
    pose: tuple
    heat: float = 0.
    ammo: int = 0
    damage: int = 0
    shots: int = 0
    hits: int = 0
    deaths: int = 0
    revive_at: int = 0
    protected_until: int = 0
    weak: bool = False
    hot: bool = False
    locked_until: int = 0
    buffer: float = 60.
    chassis_until: int = 0
    boost_until: int = 0
    last_card: tuple = ('', -1000)
    active: dict = field(default_factory=dict)
    cards: set = field(default_factory=set)
    plates: dict = field(default_factory=dict)
    last_shot: int = -1
    hit_sequence: int = 0
    compression: float | None = None
    heal_fraction: float = 0.
    offline: bool = False
    offline_ticks: int = 0
    missing: set = field(default_factory=set)
    ejected: bool = False
    yellow: int = 0
    last_yellow: int = -10000
    yellow_rate: int = 0
    blind_until: int = 0
    zone_ticks: int = 0
    coupled_ticks: int = 0
    coupled: bool = False
    watts: float = 0.
    heading: float = 0.
    roof_clearance_m: float | None = None
    roof_contact_ticks: int = 0
    pitch_rad: float = 0.0
    roll_rad: float = 0.0

    @property
    def active_robot(self):
        return bool(self.hp and not self.offline and not self.ejected)

    @property
    def rid(self):
        return self.slot + (100 if self.team == 'blue' else 0)

    all_sentry: bool = False
    fold_rad: float = math.radians(81)
    fold_request: float = math.radians(81)
    posture_ready: bool = True
    base_z: float | None = None

    def __post_init__(self):
        self.role = 7 if self.all_sentry else {1: 7, 3: 3, 7: 7}[self.slot]
        self.wheel_legged = self.slot == 7 and not self.all_sentry
        self.model = 'wheel_legged_v1' if self.wheel_legged else 'huananhu_demo'
        self.max_hp, self.power, self.limit, self.capacity, self.cooling = SPECS[self.role]
        if self.role == 7:
            self.ammo = 750
        self.heading = self.pose[2]
        self.hp = self.max_hp
        self.name = f'{self.team}_{self.slot}'

    def enabled(self, tick):
        return bool(self.active_robot and not self.weak and self.ammo and not self.hot
                    and 'speed' not in self.missing
                    and tick >= self.locked_until)

    def cooling_rate(self, tick):
        return self.cooling * (1.5 if tick < self.boost_until else 1.)


class League:
    def __init__(self, loadouts=None, rfid_height_mm=None, *, all_sentry=False, rfid_period_ticks=1,
                 rfid_loss=0.0, rfid_speed_gain=0.0, rfid_angle_gain=0.0, rfid_seed=0):
        if rfid_height_mm is not None and not 0 <= rfid_height_mm <= 100:
            raise ValueError('RFID height must be 0..100 mm')
        self.rfid_height_mm = rfid_height_mm
        self.tick = 0
        self.units = {f'{t}_{n}': Unit(t, n, mirror(START[n], t), all_sentry=all_sentry) for t in TEAMS for n in SLOTS}
        self.loadouts = {}
        for team in TEAMS:
            chassis, launcher = (loadouts or {}).get(team, ('hp', 'cooling'))
            if all_sentry:
                if (chassis, launcher) != ('hp', 'cooling'):
                    raise ValueError('infantry loadouts unavailable for all-sentry games')
                continue
            u = self.units[team+'_3']
            if chassis not in ('hp', 'power') or launcher not in ('cooling', 'burst'):
                raise ValueError('invalid infantry selection')
            if chassis == 'power':
                u.hp, u.max_hp, u.power = 300, 300, 90
            if launcher == 'burst':
                u.capacity, u.cooling = 230, 14
            self.loadouts[team] = (chassis, launcher)
        self.warning = dict.fromkeys(TEAMS, bytes(3))
        self.warning_counts = Counter()
        self.meter = {}
        self.control = dict.fromkeys(TEAMS, 600)
        self.gold = dict.fromkeys(TEAMS, 200)
        self.bonuses = {t: set() for t in TEAMS}
        self.owner = dict.fromkeys(ZONES)
        self.progress = {z: dict.fromkeys(TEAMS, 0) for z in ZONES}
        self.present = {z: set() for z in ZONES}
        self.winner = None
        self.reason = None
        self.events = []
        self.configure_rfid(rfid_period_ticks, rfid_loss, rfid_speed_gain, rfid_angle_gain, rfid_seed)

    def configure_rfid(self, period_ticks, loss, speed_gain, angle_gain, seed):
        self.rfid_period_ticks = max(1, int(period_ticks))
        self.rfid_loss = loss
        self.rfid_speed_gain = speed_gain
        self.rfid_angle_gain = angle_gain
        self._rfid_rng = random.Random(f'rmul-rfid-{seed}') if loss or speed_gain or angle_gain else None
        if self._rfid_rng is not None:
            self._rfid_tick = self.tick - 1
            self._rfid_positions = {n: u.pose[:2] for n, u in self.units.items()}
        # Conditions selects the preset after League has already read the spawn cards.
        if self.tick == 0:
            for u in self.units.values():
                u.active.clear()
                u.last_card = ('', -1000)
        self.refresh()

    def _rfid_missed(self, u):
        if self.tick % self.rfid_period_ticks:
            return True
        if self._rfid_rng is None:
            return False
        # Relative to chassis yaw, with no directional penalty at rest.
        x, y, yaw = u.pose
        px, py = self._rfid_previous[u.name]
        dx, dy = x-px, y-py
        speed = math.hypot(dx, dy) * HZ / self._rfid_elapsed
        offset = math.atan2(dy, dx) - yaw if speed else 0.
        return self._rfid_draw[u.name] < rfid_drop_probability(
            self.rfid_loss, speed, offset, self.rfid_speed_gain, self.rfid_angle_gain)

    def refresh(self):
        """Raw card detection and the separate two-second activation grace period."""
        if self._rfid_rng is not None:
            # Multiple refreshes per tick share a draw and the previous tick's position.
            if self.tick != self._rfid_tick:
                self._rfid_elapsed = self.tick - self._rfid_tick
                self._rfid_previous = self._rfid_positions
                self._rfid_tick = self.tick
                if self.tick % self.rfid_period_ticks == 0:
                    self._rfid_draw = {n: self._rfid_rng.random() for n in self.units}
            self._rfid_positions = {n: u.pose[:2] for n, u in self.units.items()}
            if self.tick == 0:
                self._rfid_previous = self._rfid_positions
        for u in self.units.values():
            u.cards.clear()
            if not u.active_robot:
                u.active.clear()
                continue
            u.active = {c: end for c, end in u.active.items() if end > self.tick}
            if self._rfid_missed(u):
                continue
            height_mm = effective_rfid_height_mm(u, self.rfid_height_mm)
            if reads_card(u.pose, SUPPLY[u.team], height_mm):
                u.cards.add('home')
                u.weak = False
                u.protected_until = 0
            if reads_card(u.pose, EXIT[u.team], height_mm):
                u.cards.add('exit')
            u.cards.update(z for z, rect in ZONES.items() if reads_card(u.pose, rect, height_mm))
            if u.cards:
                card, last = u.last_card
                if u.cards == {'home'} or u.cards == {'exit'}:
                    now = next(iter(u.cards))
                    if card in ('home', 'exit') and card != now and self.tick-last <= 3*HZ:
                        u.boost_until = self.tick + 60*HZ
                        self.events.append(('tunnel', u.name))
                    u.last_card = (now, self.tick)
                else:
                    u.last_card = ('', self.tick)
            for card in u.cards:
                u.active[card] = self.tick + 2*HZ
        for z in ZONES:
            self.present[z] = {u.team for u in self.units.values() if u.hp and not u.weak and z in u.active}

    def buy(self, u, count):
        if (self.winner or u.role == 7 or not u.active_robot or 'home' not in u.active
                or type(count) is not int or count <= 0 or count % 10):
            return False
        if count > self.gold[u.team]:
            return False
        self.gold[u.team] -= count
        u.ammo += count
        self.events.append(('buy', u.name, count))
        return True

    def launch(self, u, speed):
        if self.winner or not u.enabled(self.tick) or not math.isfinite(speed) or speed <= 0:
            return False
        # Protocol table 1-17 has one integer Hz byte. First shot has no interval.
        rate = 0 if u.last_shot < 0 else int(HZ/max(1, self.tick-u.last_shot)+.5)
        u.last_shot = self.tick
        u.ammo -= 1
        u.shots += 1
        self.events.append(('shot', u.name, 17, rate, speed))
        u.heat += 10
        u.hot = u.heat > u.capacity
        if u.heat >= u.capacity + 100:  # Fig. 3-12 includes equality.
            u.locked_until = END
        if speed > u.limit:
            lock = 15 if speed < u.limit+5 else 20 if speed < u.limit+10 else 300
            u.locked_until = max(u.locked_until, self.tick + lock*HZ)
        return True

    def hit(self, shooter, target, plate, normal_speed, position=None):
        """Resolve a detected impact from a previously admitted launch."""
        if (self.winner or not target.active_robot or f'armor{plate}' in target.missing
                or shooter.team == target.team or not math.isfinite(normal_speed)
                or normal_speed <= 12
                or self.tick < target.plates.get(plate, 0)):
            return 0
        target.plates[plate] = self.tick + 1
        # Local armor detection (table 1-16) precedes server-side immunity.
        if position is not None:
            target.hit_sequence = (target.hit_sequence+1) & 0xffff
            self.events.append(('impact', target.name, plate, target.hit_sequence, *position))
        if self.tick < target.protected_until:
            return 0
        damage = 20
        if 'R' in target.active or 'B' in target.active:
            damage = damage * 3 // 4
        damage = min(target.hp, damage)
        target.hp -= damage
        shooter.hits += 1
        shooter.damage += damage
        self.events.append(('hit', shooter.name, target.name, damage))
        if not target.hp:
            self.death(target)
        return damage

    def death(self, u):
        u.hp = 0
        u.deaths += 1
        u.heat, u.hot, u.buffer = 0., False, 60.
        u.heal_fraction = 0.
        u.active.clear()
        u.cards.clear()
        u.last_card = ('', self.tick)
        u.zone_ticks = 0
        team = u.team
        self.control[team] = max(0, self.control[team]-10)
        gap = self.control[other(team)] - self.control[team]
        percent = 50 if gap >= 400 else 67 if gap >= 200 else 100
        u.revive_at = 0 if u.ejected else self.tick + u.deaths * percent
        self.events.append(('death', u.name, u.revive_at))

    def warn(self, team, level, u=None):
        rid = u.rid if u else 0
        key = team, level, rid
        self.warning_counts[key] += 1
        data = (level, rid, self.warning_counts[key])
        self.warning[team] = bytes(data)
        self.events.append(('warning', team, *data))

    def penalty(self, kind, subject):
        """Table 6-2. Manual rulings are inputs, never inferred from collision intent."""
        if self.winner:
            return
        if kind == 'forfeit':
            self.warn(subject, 4)
            self.control[subject] = 0
            self.winner, self.reason = other(subject), 'forfeit'
            return
        u = None if kind == 'both' else self.units[subject]
        if u and u.ejected:
            return
        if kind == 'red':
            self.warn(u.team, 3, u)
            u.ejected = True
            if u.hp:
                self.death(u)
            u.revive_at = 0
            return
        if kind == 'yellow':
            u.yellow += 1
            u.yellow_rate = 2*u.yellow_rate if self.tick-u.last_yellow < 30*HZ else 15
            u.last_yellow = self.tick
            self.warn(u.team, 2, u)
        elif kind == 'both':
            for team in TEAMS:
                self.warn(team, 1)
        else:
            raise ValueError(kind)
        for v in self.units.values():
            if not v.active_robot or (u and v.team != u.team):
                continue
            percent = u.yellow_rate if v is u else 5
            v.hp = max(1, v.hp-(v.max_hp*percent+50)//100)
            if v is u and v.role == 7:
                v.chassis_until = max(v.chassis_until, self.tick+2*HZ)
            elif v.role == 3:
                v.blind_until = max(v.blind_until, self.tick)+(5 if v is u else 2)*HZ
        if u and u.yellow >= 3:
            self.penalty('red', u.name)

    def incident(self, kind, name, value=None):
        if self.winner:
            return
        if kind in ('both', 'yellow', 'red', 'forfeit'):
            self.penalty(kind, name)
            return
        u = self.units[name]
        if kind == 'modules':
            u.missing = set(value)
            u.offline = 'main' in u.missing
            if not u.offline:
                u.offline_ticks = 0
            else:
                u.last_card = ('', self.tick)
                u.cards.clear()
                u.active.clear()
        elif kind == 'watts':
            if value is None:
                self.meter.pop(name, None)
            else:
                self.meter[name] = value
        elif kind == 'coupled':
            u.coupled = value
        elif kind == 'collision':
            if (not u.active_robot or f'armor{value}' in u.missing
                    or self.tick < u.plates.get(value, 0)):
                return
            u.plates[value] = self.tick+1
            self.events.append(('hurt', name, 0x50 | value))
            if self.tick >= u.protected_until:
                u.hp = max(0, u.hp-2)
                if not u.hp:
                    self.death(u)
        else:
            raise ValueError(kind)
        self.events.append((kind, name, value))

    def supervision(self, u):
        # R43 starts only after the referee attributes a coupling to this robot.
        u.coupled_ticks = u.coupled_ticks+1 if u.coupled and not u.ejected else 0
        if u.coupled_ticks > 10*HZ and (u.coupled_ticks-10*HZ-1) % (20*HZ) == 0:
            self.penalty('yellow', u.name)
        in_zone = u.active_robot and inside(u.pose, SUPPLY[other(u.team)])
        u.zone_ticks = u.zone_ticks+1 if in_zone else 0
        if u.zone_ticks > 3*HZ and (u.zone_ticks-3*HZ-1) % (10*HZ) == 0:
            self.penalty('yellow', u.name)
        u.roof_clearance_m = None
        if u.active_robot and u.all_sentry:
            from rmul.folding import clearance, height
            u.roof_clearance_m = clearance(u.pose, height(u))
        elif u.active_robot and u.wheel_legged and u.compression is not None:
            from rmul.field import tunnel_clearance_m
            height = (max(0.20, min(0.38, 0.38 - u.compression))
                      + attitude_height_margin_m(u.pitch_rad, u.roll_rad))
            u.roof_clearance_m = tunnel_clearance_m(u.pose, height)
        if u.roof_clearance_m is not None and u.roof_clearance_m < 0:
            u.roof_contact_ticks += 1
            if u.roof_contact_ticks == 1 or u.roof_contact_ticks % (HZ // 2) == 0:
                self.events.append(('roof_contact', u.name, round(u.roof_clearance_m * 1000.0, 2)))
                u.hp = max(0, u.hp - 4)
                if not u.hp:
                    self.death(u)
                    return
        else:
            u.roof_contact_ticks = 0
        if u.ejected:
            return
        if u.offline:
            if not u.hp:
                u.revive_at += 1
                return
            u.offline_ticks += 1
            if u.offline_ticks % HZ == 0:
                u.hp = max(0, u.hp-(u.max_hp*5+50)//100)
                self.events.append(('offline_loss', u.name, u.hp))
        elif u.hp and self.tick % (HZ//2) == 0:
            for module in sorted(u.missing - {'speed'}):
                code = 0x20 if module == 'capacitor' else 0x10 | int(module[-1])
                self.events.append(('hurt', u.name, code))
                u.hp = max(0, u.hp-4)
        else:
            return
        if not u.hp:
            self.death(u)

    def capture(self):
        # One update per second. Drain the preceding second's owners before transferring control.
        for z, p in self.progress.items():
            owner = self.owner[z]
            if owner:
                rival = other(owner)
                self.control[rival] = max(0, self.control[rival]-1)
            sides = self.present[z]
            if len(sides) == 1:
                side, = sides
                opp = other(side)
                if p[opp]:
                    p[opp] -= 1
                else:
                    p[side] = min(5, p[side]+1)
                    if p[side] == 5:
                        self.owner[z] = side
            elif not sides and owner:
                p[owner] -= 1
            if owner and not p[owner]:
                self.owner[z] = None
            if self.owner[z] != owner:
                self.events.append(('control', z, self.owner[z]))

    def totals(self, team):
        allies = [u for u in self.units.values() if u.team == team]
        return self.control[team], sum(u.damage for u in allies), sum(u.hp for u in allies)

    def recovery(self, u):
        if 'home' not in u.active:
            return 0
        gap = self.control[other(u.team)] - self.control[u.team]
        return 50 if gap >= 400 else 33 if gap >= 200 else 25

    def settle(self):
        for team in TEAMS:
            for threshold in (200, 400):
                if (self.control[other(team)]-self.control[team] >= threshold
                        and threshold not in self.bonuses[team]):
                    self.bonuses[team].add(threshold)
                    self.gold[team] += 200
                    self.events.append(('comeback', team, threshold))
        if min(self.control.values()) > 0 and self.tick < END:
            return
        if self.control['red'] == self.control['blue'] == 0:
            self.winner = self.reason = 'draw'
            return
        red, blue = map(self.totals, TEAMS)
        self.winner = 'red' if red > blue else 'blue' if blue > red else 'draw'
        self.reason = next((k for k, a, b in zip(('control', 'damage', 'hp'), red, blue) if a != b), 'draw')

    def step(self, impacts=(), watts=None):
        if self.winner:
            raise RuntimeError('match finished')
        self.tick += 1
        for u in self.units.values():
            self.supervision(u)
            if not u.hp and not u.ejected and not u.offline and self.tick >= u.revive_at:
                u.hp = u.max_hp // 5
                u.weak = True
                u.protected_until = self.tick + 30*HZ
                self.events.append(('revive', u.name))
        self.refresh()
        if self.tick % 2 == 0:
            for u in self.units.values():
                if not u.active_robot:
                    u.watts = 0.
                    continue
                u.heat = max(0., u.heat - u.cooling_rate(self.tick)/10)
                if u.heat < 1e-8:
                    u.heat, u.hot = 0., False
                power = self.meter.get(u.name, (watts or {}).get(u.name, 0.))
                if self.tick < u.chassis_until:
                    power = 0.
                u.watts = power
                u.buffer = min(60., max(0., u.buffer + (u.power-power)/10))
                if u.buffer == 0 and self.tick >= u.chassis_until:
                    u.chassis_until = self.tick + 5*HZ
                    self.events.append(('power_cut', u.name, u.chassis_until))
                if 'home' in u.active:
                    u.heal_fraction += self.recovery(u)*u.max_hp/1000
                    gain = math.floor(u.heal_fraction+.5)
                    u.hp = min(u.max_hp, u.hp + gain)
                    u.heal_fraction = 0. if u.hp == u.max_hp else u.heal_fraction-gain
        if self.tick % HZ == 0:
            if self.tick in (60*HZ, 120*HZ, 180*HZ, 240*HZ):
                for team in TEAMS:
                    self.gold[team] += 200 if self.tick < 180*HZ else 300
            self.capture()
        # All projectiles already in flight are adjudicated, even if their shooter dies this tick.
        for hit in impacts:
            self.hit(*hit)
        if any(event[0] == 'death' for event in self.events):
            self.refresh()
        self.settle()

    def event_payloads(self):
        """Immediate local notifications. Multiple plates may trigger in the same tick."""
        for kind, name, *data in self.events:
            if kind == 'warning':
                for robot in self.units.values():
                    if robot.team == name:
                        yield robot.name, '0x0104', bytes(data)
            elif kind == 'hurt':
                yield name, '0x0206', struct.pack('<BHhh', data[0], self.units[name].hit_sequence, 0, 0)
            elif kind == 'shot':
                _, hz, speed = data
                yield name, '0x0207', struct.pack('<BBBf', 1, 1, hz, speed)
            elif kind == 'impact':
                plate, seq, x, y = data
                yield name, '0x0206', struct.pack('<BHhh', plate, seq, x, y)

    def payloads(self, u):
        """Little-endian referee data fields only, no serial framing or fabricated UNIX clock."""
        team, enemy = u.team, other(u.team)
        hp = [self.units[f'{team}_{i}'].hp for i in SLOTS]
        control, damage, _ = self.totals(team)
        theirs, rival_damage, _ = self.totals(enemy)
        supply = int(any('home' in v.active for v in self.units.values() if v.team == team))
        events = 0
        rfid = int('home' in u.cards)
        for i, z in enumerate(ZONES):
            mask = int(team in self.present[z]) + 2*int(enemy in self.present[z])
            owner = self.owner[z]
            held = 0 if not owner else 1 if owner == team else 2
            events |= (mask | held << 2) << (16+4*i)
            rfid |= int(z in u.cards) << (11+i)
        rid = u.rid
        live = bool(u.active_robot and not self.winner)
        power = int(live) | int(live and self.tick >= u.chassis_until) << 1 | int(live and u.enabled(self.tick)) << 2
        data = {
            '0x0001': struct.pack('<BHQ', 0x54 if self.winner else 0x44, 0 if self.winner else 300-self.tick//HZ, 0),
            '0x0003': struct.pack('<4Hh7H', hp[0], 0, hp[1], 0, damage-rival_damage, hp[2], 0, 0, 0, 0, control, theirs),
            '0x0101': struct.pack('<II', supply, events),
            '0x0104': self.warning[team],
            '0x0201': struct.pack('<BB5HfB', rid, 1, u.hp, u.max_hp, round(u.cooling_rate(self.tick)),
                                  u.capacity, u.power, u.limit, power),
            '0x0202': struct.pack('<8x3H', int(u.buffer), int(u.heat), 0),
            # Map coordinates in metres, local north = +Y. No physical positioning module.
            '0x0203': struct.pack('<fff', *u.pose[:2], (90-math.degrees(u.heading))%360),
            '0x0204': struct.pack('<BHBBH', self.recovery(u), round(u.cooling_rate(self.tick)-u.cooling),
                                  25 if 'R' in u.active or 'B' in u.active else 0, 0, 0),
            '0x0208': struct.pack('<4H', u.ammo, 0, self.gold[team], 0),
            '0x0209': struct.pack('<IH', rfid if not self.winner else 0, 0)}
        if self.winner:
            data['0x0002'] = bytes([('draw', 'red', 'blue').index(self.winner)])
        return data

#!/usr/bin/env python3
"""Custom dual-sentry RMUL 3V3. Run a full headless match or add --gazebo for Fortress."""
import argparse
from collections import Counter
from contextlib import nullcontext
import hashlib
import json
import math
from pathlib import Path
import random
import yaml

from rmul.rules_2027 import BENCH, END, HZ, League, START, SUPPLY, TEAMS, ZONES, inside, mirror, other
from rmul.tactics import ROOT
from rmul import folding
from rmul.field import BOXES, field_report, overview, passable
from rmul.match import prepare, scenarios, series_result, export_wire
from rmul.conditions import Conditions, add_environment_args, resolve_environment
from rmul.sentry_bt import STYLES, SentryTree
from rmul.control import Operator, autonomous
from rmul.team_policy import ACTIONS, AGENTS, PERIOD, VERSION_V2, TeamPolicy, inputs
from learning.decision_interface import INTENTS, ScriptedOrOnnxRlPolicy, TacticalObservation
from rmul.referee import aim_at, plates


# Red routes in CAD coordinates. The blue side is a half-turn around (0, 1).
ROUTES = {1: [(-5.5, -.9), (-.95, -.9), (-.95, .12)],
          3: [(-4.55, 1.8), (-2.5, 1.8)],
          7: [(-.72, 4.46), (-.72, 1.8)]}


def clear(start, end):
    for box in BOXES:
        lo, hi = 0., 1.
        for a, b, (left, right) in zip(start, end, box):
            if max(a, b) < left or min(a, b) > right:
                break
            if a != b:
                p, q = (left-a)/(b-a), (right-a)/(b-a)
                lo, hi = max(lo, min(p, q)), min(hi, max(p, q))
                if lo > hi:
                    break
        else:
            return False
    return True


def crouch(u):
    x, y = mirror(u.pose[:2], u.team)
    return u.wheel_legged and y > 4 and -4.08 <= x <= -1.08


def armor_z(u):
    if hasattr(u, "lg_armor_z"):
        return u.lg_armor_z
    x, y = mirror(u.pose[:2], u.team)
    if u.all_sentry:
        # Fixed chassis armor, independent of the moving upper assembly.
        if u.base_z is not None:
            return u.base_z + .134
        return .2145
    if u.role == 3 and -3.5 <= x <= -1.5 and 0 <= y <= 4.06:
        return .595
    if u.wheel_legged and u.compression is not None:
        return .395-u.compression
    return .215 if crouch(u) else .395


# Pitch pivot and barrel geometry of the six generated SDF models.
BARREL = .06
GRAVITY = 9.81


def pivot(u):
    x, y, yaw = u.pose
    z = armor_z(u)-.075
    if u.all_sentry:
        z += folding.height(u)-folding.PROFILE['cad_height_m']
    return x+.09*math.cos(yaw), y+.09*math.sin(yaw), z


def first_body(units, shooter, start, end):
    """First entry into a chassis box in this tick. Plate indices are front/left/back/right."""
    nearest = None
    for v in units:
        if v is shooter or any(abs(c-a) > abs(b-a)+.21 for a,b,c in zip(start,end,v.pose[:2])):
            continue
        cx, cy, yaw = v.pose
        co, si = math.cos(yaw), math.sin(yaw)
        def local(p):
            x, y = p[0]-cx, p[1]-cy
            return x*co+y*si, y*co-x*si, p[2]-armor_z(v)
        a, b = local(start), local(end)
        lo, hi, face = 0., 1., None
        for i, (x, y, radius) in enumerate(zip(a, b, (.16, .13, .035))):
            if min(x,y) > radius or max(x,y) < -radius:
                break
            if x == y:
                continue
            near, far = sorted(((-radius-x)/(y-x), (radius-x)/(y-x)))
            if near > lo:
                lo = near
                face = None if i == 2 else (i if y < x else i+2)
            hi = min(hi, far)
            if hi < lo:
                break
        else:
            if nearest is None or lo < nearest[0]:
                point = tuple(x+lo*(y-x) for x,y in zip(start,end))
                nearest = lo, v, face, point
    return nearest


def visible(game, u, camera=0., half_fov=math.pi):
    """Camera geometry only. Teammates and wrecks also occlude the shot."""
    origin = pivot(u)
    candidates = sorted((v for v in game.units.values() if v.team != u.team and v.active_robot),
                        key=lambda v: math.dist(u.pose[:2], v.pose[:2]))
    for target in candidates:
        bearing = math.atan2(target.pose[1]-origin[1], target.pose[0]-origin[0])
        if abs(math.remainder(bearing-u.pose[2]-camera, math.tau)) > half_fov:
            continue
        _, point = aim_at((*origin[:2], u.pose[2]), target.pose)
        end = (*point, armor_z(target))
        d = math.dist(origin, end)
        if d < .1 or not clear(origin, end):
            continue
        direction = tuple((b-a)/d for a, b in zip(origin, end))
        for v in game.units.values():
            if v is u or v is target:
                continue
            delta = tuple(b-a for a, b in zip(origin, (*v.pose[:2], armor_z(v))))
            along = sum(a*b for a, b in zip(direction, delta))
            if 0 < along < d and sum(x*x for x in delta)-along**2 < .2**2:
                break
        else:
            yield target, end[2]


def firing_view(u, pose, target, height):
    x, y, heading = pose
    origin = x+.09*math.cos(heading), y+.09*math.sin(heading), pivot(u)[2]
    yaw, point = aim_at((*origin[:2], heading), target.pose)
    end = (*point, height)
    d = math.dist(origin, end)
    if d < .1:
        return None
    direction = tuple((b-a)/d for a, b in zip(origin, end))
    # Estimate gravity drop from the muzzle, excluding travel inside the barrel.
    horizontal = math.dist(origin[:2], point)
    pitch = math.asin(direction[2])
    for _ in range(2):
        duration = max(0., horizontal/math.cos(pitch)-BARREL)/u.limit
        drop = .5*GRAVITY*duration**2
        if u.all_sentry:
            # Drag increases travel time. Use the same integrator as flight.
            p, v = (BARREL*math.cos(pitch), 0., BARREL*math.sin(pitch)), (
                u.limit*math.cos(pitch), 0., u.limit*math.sin(pitch))
            for _ in range(HZ*folding.SUBSTEPS):
                nxt, v = folding.advance(p, v, 1/(HZ*folding.SUBSTEPS))
                if nxt[0] >= horizontal:
                    z = p[2]+(nxt[2]-p[2])*(horizontal-p[0])/(nxt[0]-p[0])
                    drop = horizontal*math.tan(pitch)-z
                    break
                p = nxt
        pitch = math.atan2(end[2]-origin[2]+drop, horizontal)
    if abs(pitch) <= .18:
        return target, yaw, pitch, d, direction
    return None


def sight(game, u):
    for target, height in visible(game, u):
        view = firing_view(u, u.pose, target, height)
        if view:
            return view
    return None


class Arena:
    """Shared rules and tactics. Gazebo supplies measured poses in place of kinematic motion."""
    def sight(self, game, u):
        return self.view(u) if self.conditions else sight(game, u)

    def __init__(self, seed=27, policies=None, nominal=False, race=False, teams=None,
                 *, match_speed: bool = False, autonomy=False, robots=None, operator=None, realism='ideal',
                 loadouts=None, rfid_height_mm=None, all_sentry=False, trees=None):
        self.game = League(loadouts, rfid_height_mm, all_sentry=all_sentry)
        self.trees = {t: SentryTree(style) for t, style in (trees or {}).items()}
        self.incidents = {}
        self.pregame = []
        self.void = False
        self.race = race
        self.match_speed = match_speed
        self.spec = None
        if (nominal or race) and not all_sentry:
            path = ROOT/'config/algorithm_framework/robots/wheel_legged_v1.yaml'
            self.spec = yaml.safe_load(path.read_text())
        self.rng = random.Random(seed)
        self.policies = {team: ScriptedOrOnnxRlPolicy(path) for team, path in (policies or {}).items()}
        self.teams = {team: TeamPolicy.load(path) for team, path in (teams or {}).items()}
        self.robots = {n: TeamPolicy.load(path) for n,path in (robots or {}).items()}
        if any(actor.all_sentry != all_sentry for actor in (*self.teams.values(), *self.robots.values())):
            raise ValueError('policy roster must match --all-sentry selection')
        self.operator = operator
        self.autonomy = autonomy
        self.conditions = Conditions(self.game, seed, realism) if realism != 'ideal' else None
        self.profile = self.conditions.profile if self.conditions else 'ideal'
        self.extended = any(model.version == VERSION_V2
                            for model in (*self.teams.values(), *self.robots.values()))
        self.orders = {}
        self.sources = dict.fromkeys(AGENTS, 'route')
        self.devices = {}
        self.observed = {}
        self.views = {}
        self.paths = {n: [mirror(p, u.team) for p in ROUTES[u.slot]] for n, u in self.game.units.items()}
        if all_sentry:
            # The folded head overhangs to the left. Centre the CAD envelope,
            # not the base origin, in the 800 mm opening in both directions.
            lane = 4.46 + folding.PROFILE['lane_body_center_y_m']
            for u in self.game.units.values():
                if u.slot == 1:
                    # Keep a body width clear of the support vehicle on the deck approach.
                    self.paths[u.name] = [mirror(p, u.team) for p in
                        ((-5.5, -1.48), (-.95, -1.48), (-.95, .12))]
                if u.slot == 3:
                    # No ramp on the 200 mm deck. Guard the approach from floor level.
                    self.paths[u.name] = [mirror(p, u.team) for p in
                        ((-4.55, -.55), (-2.5, -.55))]
                if u.slot == 7:
                    self.paths[u.name] = [mirror(p, u.team) for p in
                        ((-3.72, lane), (-1.15, lane), (-.72, lane), (-.72, 1.8))]
        self.index = dict.fromkeys(self.paths, 0)
        self.returning = set()
        self.flight = []
        self.traces = []
        self.fire_state = {}
        self.fire_counts = {n: Counter() for n in self.game.units}
        self.gimbal = dict.fromkeys(self.game.units, (0., 0.))
        self.spin = dict.fromkeys(self.paths, 0.)
        self.scan_direction = dict.fromkeys(self.paths, 1)
        self.next_fire = dict.fromkeys(self.paths, 0)
        self.feed_due = {}
        self.velocity = dict.fromkeys(self.paths, (0., 0., 0.))
        self.actual_vel = dict.fromkeys(self.paths, (0., 0.))  # world frame, m/s
        self.accel_watts = dict.fromkeys(self.paths, 0.)
        self.aim = dict.fromkeys(self.paths, (0., 0.))
        self.intents = {}
        self.max_displacement = dict.fromkeys(self.paths, 0.)
        self.leg_height = dict.fromkeys(self.paths, .38)

    def lower(self, u):
        if u.all_sentry:
            return folding.approach(u.pose)
        # Begin compression before the return turn. At race speed the previous
        # x-only trigger left less distance than the gate's stopping distance.
        x, y = mirror(u.pose[:2], u.team)
        return crouch(u) or (self.race and u.wheel_legged and y > 4 and -1.08 < x < -.4)

    def observation(self, u):
        """Return estimated pose and tactical contact. Only a fresh local fix permits fire."""
        if not self.conditions:
            view = sight(self.game, u) if u.active_robot else None
            return u.pose, view[0] if view else None
        if self.conditions.sample_tick != self.game.tick:
            self.views.clear()
            self.conditions.perceive(self.game, self.gimbal, visible)
        return self.conditions.pose(u), self.conditions.contacts[u.name]

    def view(self, u):
        if not u.active_robot:
            return None
        if not self.conditions:
            return sight(self.game, u)
        pose, contact = self.observation(u)
        if u.name not in self.views:
            self.views[u.name] = (firing_view(u, pose, contact, contact.height)
                                  if contact and contact.confidence == 1. else None)
        return self.views[u.name]

    def decide(self):
        for team in TEAMS:
            names = [n for n in AGENTS if n.startswith(team+'_')]
            if not (team in self.trees or self.autonomy or team in self.teams or any(n in self.robots for n in names)):
                continue
            x, masks = inputs(self, team)
            choices = self.trees[team].select(x, masks) if team in self.trees else None
            for i, name in enumerate(names):
                if name.endswith('_7') and team in self.policies:
                    continue
                row = x[i]
                px, py = row[3]*6, row[4]*4+1
                self.observed[name] = dict(
                    pose=mirror((px, py, math.atan2(row[6], row[5])), team),
                    enemy=mirror((px+row[15]*12, py+row[16]*8), team) if row[14] else None)
                model = self.robots.get(name, self.teams.get(team))
                if model:
                    action = model.select(x[i:i+1], masks[i:i+1])[0]
                    self.orders[name] = ACTIONS[action]
                elif choices is not None:
                    self.orders[name] = ACTIONS[choices[i]]
                elif self.autonomy:
                    self.orders[name] = autonomous(x[i], masks[i])

    def strategy(self, u, view):
        g, name = self.game, u.name
        self.sources[name] = ('robot_ppo' if name in self.robots else 'ppo' if u.team in self.teams
                              else 'bt' if u.team in self.trees else 'rules' if self.autonomy else 'ppo' if name in self.orders else 'route')
        if not u.active_robot:
            return 'hold', False
        if u.role == 3 and 'home' in u.active and u.ammo == 0:
            g.buy(u, min(100, g.gold[u.team]//10*10))
        intent, trigger = self.orders.get(name, 'engage'), True
        if u.wheel_legged and u.team in self.policies and name not in self.robots:
            self.sources[name] = 'legacy'
            pose = self.conditions.pose(u) if self.conditions else u.pose
            if self.conditions:
                view = self.view(u)
                fields = self.conditions.latest[name][1]
                linked = self.conditions.status(name, g.tick)['link']
                scores = tuple(round(v*600) for v in fields[:2]) if linked else (0, 0)
            else:
                scores = (g.control[u.team], g.control[other(u.team)])
            obs = TacticalObservation(pose, self.velocity[name], .20 if crouch(u) else .38, u.hp, u.heat,
                                      u.ammo, view[0].pose if view else None, bool(view),
                                      scores, 'rl_policy', 'F', g.tick/HZ)
            logits = self.policies[u.team].logits(obs)
            intent, trigger = INTENTS[int(logits[:len(INTENTS)].argmax())], logits[6] > 0
        if self.operator and self.operator.robot == name:
            intent = 'hold'
        if u.weak or (not u.ammo and u.role == 3) or intent == 'retreat_heal':
            self.returning.add(name)
        if name in self.returning:
            if 'home' in u.cards and u.hp == u.max_hp and u.ammo:
                self.returning.remove(name)
            else:
                return 'retreat_heal', trigger
        return intent, trigger

    def drive(self, u, intent):
        name, path = u.name, self.paths[u.name]
        if intent == 'hold' or self.game.tick < u.chassis_until:
            return (0., 0., 0.)
        i = self.index[name]
        back = intent == 'retreat_heal'
        home = mirror(START[u.slot][:2], u.team)
        goal = (path[i-1] if i else home) if back else path[i]
        if intent == 'flank' and i == len(path)-1 and not u.wheel_legged:
            goal = mirror({1: (-.36, -.12), 3: (-2.85, 2.1), 7: (-1.08, 2.18)}[u.slot], u.team)
            if u.all_sentry and u.slot == 3:
                goal = mirror((-1.8, -.55), u.team)
        if not back and u.wheel_legged and i == 1 and len(path) == len(ROUTES[u.slot]):
            if intent == 'tunnel_cross':
                goal = path[0]
            elif intent == 'flank':
                goal = mirror((-1.08, 2.18), u.team)
            elif intent == 'patrol':
                goal = mirror((-.72, 2.85), u.team)
        x, y, yaw = u.pose
        dist = math.dist((x, y), goal)
        if dist < .06:
            self.index[name] = max(0, i-1) if back else min(len(path)-1, i+1)
            return (0., 0., 0.)
        if inside(goal, SUPPLY[other(u.team)]):
            return (0., 0., 0.)
        error = math.remainder(math.atan2(goal[1]-y, goal[0]-x)-yaw, math.tau)
        if self.match_speed:
            cap = .35 if self.lower(u) else 1.2 if u.wheel_legged else 1.5
            if u.all_sentry:
                # Brake before the folding zone. Match-speed drive now uses 35 W/(m/s)^2.
                cap = .35 if self.lower(u) else min(1.2, math.sqrt(2*dist))
            speed = min(cap, 2.5*dist)
        else:
            speed = min(.09 if crouch(u) else .2 if u.wheel_legged else .28, 1.5*dist)
        if u.wheel_legged:
            # Reverse out of the tunnel without turning the chassis inside it.
            if back and abs(error) > math.pi/2:
                error = math.remainder(error+math.pi, math.tau)
                speed = -speed
            limit = 1.8 if self.match_speed else .5
            if self.spec:
                spec = self.spec
                limit = spec['max_omega']
                cap = spec['max_vx'] * (spec['crouch_speed_scale'] if self.lower(u) else 1.)
                if self.match_speed:
                    limit = min(limit, 1.8)
                if self.race:
                    # Leave braking distance for the gate and one truth/command cycle.
                    cap = min(cap, math.sqrt(1.6*spec['max_ax']*max(0., dist-.06)))
                desired = math.copysign(min(cap, abs(speed) if self.match_speed else 2*dist), speed)
                dv = spec['max_ax']/HZ
                old = self.velocity[name][0]
                speed = max(old-dv, min(old+dv, desired))
            return (speed if abs(error) < .18 else 0., 0., max(-limit, min(limit, 2*error)))
        if u.all_sentry and u.slot == 7 and self.lower(u):
            _, cy, heading = mirror(u.pose, u.team)
            correction = max(-.2, min(.2, 4*(4.46+folding.PROFILE['lane_body_center_y_m']-cy)))
            forward = speed*math.cos(error+heading)
            if abs(correction) > .055 or abs(heading) > .04:
                forward = 0.
            return (forward*math.cos(heading)+correction*math.sin(heading),
                    correction*math.cos(heading)-forward*math.sin(heading),
                    max(-.4, min(.4, -3*heading)))
        return (speed*math.cos(error), speed*math.sin(error), 0.)

    def update_posture(self, u, sample):
        target = folding.PROFILE['fold_rad'] if self.lower(u) else folding.STAND
        delta = folding.RATE/HZ
        u.fold_request += max(-delta, min(delta, target-u.fold_request))
        if sample is None:
            u.fold_rad = u.fold_request
            valid = True
        else:
            measured = sample.get('pitch1_drive_joint', math.nan)
            valid = math.isfinite(measured) and -.01 <= measured <= folding.STAND+.01
            if valid:
                u.fold_rad = measured
            expected = {'pitch1_rocker_joint': measured, 'pitch1_coupler_joint': -measured,
                        'uwb_level_joint': -measured}
            if self.lower(u):
                expected.update(yaw1_joint=0., yaw2_joint=0.,
                                pitch2_joint=folding.PROFILE['aim_rad']-measured)
            valid = valid and all(abs(sample.get(k, math.inf)-v) <= .01 for k,v in expected.items())
        u.posture_ready = valid and abs(u.fold_rad-target) <= folding.PROFILE['joint_tolerance_rad']

    def update_gimbal(self, u, joints):
        name = u.name
        if joints is None:
            # Kinematic backend slews toward the preceding command, like the hardware loop.
            self.gimbal[name] = tuple(q+max(-rate/HZ, min(rate/HZ, goal-q))
                                      for q,goal,rate in zip(self.gimbal[name], self.aim[name], (4., 2.)))
            return
        sample = joints.get(name, {})
        if u.all_sentry:
            yaw = sample.get('yaw1_joint', math.nan)
            pitch = sample.get('pitch2_joint', math.nan)+u.fold_rad
            self.gimbal[name] = (yaw, pitch) if abs(yaw) <= math.pi+.01 and abs(pitch) <= .19 else None
            return
        yaw = sample.get('gimbal_yaw_joint', math.nan)
        pitch = -sample.get('gimbal_pitch_joint', math.nan)  # SDF +Y points down for positive angles.
        self.gimbal[name] = None
        if u.wheel_legged:
            left, right = (sample.get(s+'_leg_joint', math.nan) for s in ('left','right'))
            if not (-.002 <= left <= .182 and -.002 <= right <= .182 and abs(left-right) <= .01):
                return
            u.compression = (left+right)/2
        if abs(yaw) <= math.pi+.001 and abs(pitch) <= .181:
            self.gimbal[name] = yaw, pitch

    def shoot(self, u, view):
        g, name = self.game, u.name
        if u.all_sentry and (not u.posture_ready or self.lower(u)):
            return 'posture'
        if not u.enabled(g.tick):
            return 'disabled'
        if self.gimbal[name] is None:
            return 'feedback'
        if self.conditions:
            view = self.view(u)
        if not view:
            return 'no_target'
        if u.all_sentry and self.spin[name] < .98:
            return 'spinup'
        if g.tick < self.next_fire[name]:
            return 'cooldown'
        if u.heat + 10 > u.capacity:
            return 'heat'
        yaw, pitch = self.gimbal[name]
        if abs(math.remainder(yaw-view[1], math.tau)) > .03 or abs(pitch-view[2]) > .01:
            return 'tracking'
        angle = u.pose[2]+yaw
        cp = math.cos(pitch)
        axis = cp*math.cos(angle), cp*math.sin(angle), math.sin(pitch)
        base = pivot(u)
        muzzle = tuple(x+BARREL*d for x,d in zip(base,axis))
        if not clear(base, muzzle):
            return 'blocked'
        speed = u.limit
        if self.conditions:
            delay = self.conditions.cfg.get('feed_delay_ticks', 0)
            if delay and g.tick < self.feed_due.setdefault(name, g.tick + delay):
                return 'feeding'
            self.feed_due.pop(name, None)
            pitch, speed = self.conditions.scatter(name, pitch, speed)
            cp = math.cos(pitch)
        if not g.launch(u, speed):
            return 'disabled'
        if u.all_sentry:
            self.spin[name] = max(0., self.spin[name]-.12)
        self.next_fire[name] = g.tick + 8
        angle += self.rng.gauss(0., .006)
        velocity = tuple(speed*d for d in (cp*math.cos(angle), cp*math.sin(angle), math.sin(pitch)))
        if u.all_sentry:
            vx, vy = self.actual_vel[name]
            velocity = (velocity[0]+vx, velocity[1]+vy, velocity[2])
        self.flight.append((u, muzzle, velocity))
        return 'fired'

    def impacts(self):
        # Sweep the actual projectile segment each tick, with no target lock after departure.
        pending = []
        self.traces = []
        for u, start, velocity in self.flight:
            initial = start
            steps = folding.SUBSTEPS if u.all_sentry else 1
            for _ in range(steps):
                vx, vy, vz = velocity
                if u.all_sentry:
                    end, after = folding.advance(start, velocity, 1/(HZ*steps))
                else:
                    end = (start[0]+vx/HZ, start[1]+vy/HZ, start[2]+(vz-.5*GRAVITY/HZ)/HZ)
                    after = (vx, vy, vz-GRAVITY/HZ)
                body = first_body(self.game.units.values(), u, start, end)
                if not clear(start, body[3] if body else end):
                    body = None
                    break
                if body:
                    self.traces.append((u.name, initial, body[3]))
                    break
                start, velocity = end, after
            else:
                self.traces.append((u.name, initial, end))
                if abs(end[0]) <= 6.2 and abs(end[1]-1) <= 4.2 and end[2] > .08:
                    pending.append((u, end, after))
                continue
            if body is None:
                continue
            _, v, plate, point = body
            if plate is None or v.team == u.team or not v.hp:
                continue
            if u.all_sentry:
                sx, sy = self.actual_vel[v.name]
                vx += body[0]*(after[0]-vx)-sx
                vy += body[0]*(after[1]-vy)-sy
            center, (nx,ny) = tuple(plates(v.pose))[plate]
            right = (point[0]-center[0])*ny - (point[1]-center[1])*nx
            up = point[2]-armor_z(v)
            if abs(right) <= .07 and abs(up) <= .0275:
                xy = round(70+right*1000), round(27.5+up*1000)
                yield u, v, plate, -(vx*nx+vy*ny), xy
        self.flight = pending

    def step(self, measured=None, feedback=None):
        g = self.game
        if g.winner:
            raise RuntimeError('match finished')
        if measured is not None and self.spec and not self.race:
            raise ValueError('nominal kinematics cannot drive Gazebo')
        g.events.clear()
        for kind, name, value in self.incidents.get(g.tick, ()):
            if kind == 'void':
                self.void = True
            elif kind == 'pre_forfeit':
                # Table 6-2 credits 300 s without running a single policy tick.
                g.tick = END
                g.penalty('forfeit', name)
            else:
                g.incident(kind, name, value)
            if self.void or g.winner:
                self.velocity = dict.fromkeys(g.units, (0.,0.,0.))
                self.traces = []
                self.fire_state = dict.fromkeys(g.units, 'disabled')
                g.refresh()
                return
        if measured is not None:
            for name, u in g.units.items():
                if u.all_sentry:
                    self.actual_vel[name] = tuple((b-a)*HZ for a,b in zip(u.pose[:2], measured[name][:2]))
                u.pose = measured[name]
        for u in g.units.values():
            if u.active_robot:
                if u.all_sentry:
                    self.update_posture(u, None if measured is None else (feedback or {}).get(u.name, {}))
                self.update_gimbal(u, None if measured is None else (feedback or {}))
                if self.gimbal[u.name] is not None:
                    u.heading = u.pose[2] + self.gimbal[u.name][0]
        g.refresh()
        if self.operator:
            self.operator.poll(self, measured is not None)
        if g.tick % PERIOD == 0:
            self.decide()
        for name, u in g.units.items():
            view = self.view(u)
            intent, trigger = self.strategy(u, view)
            direct = None
            if self.operator:
                intent, direct = self.operator.resolve(self, u, intent)
                self.operator.counts[name][self.sources[name]] += 1
            self.intents[name] = intent
            command = self.drive(u, intent) if direct is None else direct
            if self.conditions:
                self.devices[name] = self.conditions.status(name, g.tick)
                scale = self.conditions.traction[name] if self.devices[name]['drive'] else 0.
                command = tuple(v*scale for v in command)
            if u.all_sentry and (not u.posture_ready or
                                 (self.lower(u) and folding.height(u) >= folding.HEADROOM)):
                command = (0., 0., 0.)
            self.velocity[name] = command
            if self.race and u.wheel_legged and measured is None:
                lower = self.lower(u)
                dz = self.spec['height_rate_m_s']/HZ
                previous = self.leg_height[name]
                self.leg_height[name] = max(.20, previous-dz) if lower else min(.38, previous+dz)
                height = self.leg_height[name]
                if lower and (height >= .21 if self.match_speed else height > .21):
                    self.velocity[name] = (0., 0., 0.)
            if u.active_robot:
                self.aim[name] = view[1:3] if view else (0., 0.)
                if u.all_sentry and view is None and self.gimbal[name] is not None:
                    # With no local observation, sweep the virtual camera at a finite rate.
                    # Never centre the search on an unseen opponent's simulator pose.
                    yaw = self.gimbal[name][0]
                    if abs(yaw) >= 2.65:
                        self.scan_direction[name] = -1 if yaw > 0 else 1
                    self.aim[name] = (yaw+self.scan_direction[name]*.7/HZ, 0.)
                if u.all_sentry and (self.lower(u) or not u.posture_ready):
                    self.aim[name] = (0., folding.PROFILE['aim_rad'])
            if u.all_sentry:
                powered = (u.enabled(g.tick) and u.posture_ready and not self.lower(u)
                           and intent not in ('stop','handoff') and self.gimbal[name] is not None
                           and (not self.conditions or self.devices[name]['feed']))
                # Normalized first-order flywheel stand-in, not measured motor data.
                self.spin[name] += (float(powered)-self.spin[name])*(1-math.exp(-1/(HZ*.16)))
            if self.conditions and not self.devices[name]['feed']:
                state = 'fault'
            elif intent in ('stop', 'handoff'):
                state = 'idle'
            else:
                state = self.shoot(u, view) if trigger or name in self.feed_due else 'idle'
            if state != 'feeding':
                self.feed_due.pop(name, None)
            self.fire_state[name] = state
            self.fire_counts[name][state] += 1
        cfg = self.conditions.cfg if self.conditions and measured is None else {}
        inertia = 'accel_max' in cfg or (measured is None and any(u.all_sentry for u in g.units.values()))
        if measured is None:
            for name, u in g.units.items():
                if self.race and u.wheel_legged:
                    u.compression = .38-self.leg_height[name]
                vx, vy, omega = self.velocity[name]
                x, y, yaw = u.pose
                wx, wy = vx*math.cos(yaw)-vy*math.sin(yaw), vx*math.sin(yaw)+vy*math.cos(yaw)
                if inertia:
                    ox, oy = self.actual_vel[name]
                    grip = 1 - cfg.get('slip_ratio', 0.)
                    dx, dy = wx*grip-ox, wy*grip-oy
                    limit = cfg.get('accel_max', 1.5 if self.match_speed else .30)
                    if ox*dx + oy*dy < 0:
                        limit = cfg.get('brake_max', limit)
                    scale = min(1., limit/HZ/max(math.hypot(dx, dy), 1e-12))
                    nx, ny = ox+dx*scale, oy+dy*scale
                    # Integrate the mean speed even when braking to rest in one tick.
                    wx, wy = (ox+nx)/2, (oy+ny)/2
                    if not u.active_robot or g.tick < u.chassis_until:
                        wx = wy = nx = ny = omega = 0.
                end = (x+wx/HZ, y+wy/HZ)
                height = self.leg_height[name] if self.race else .20 if crouch(u) else .38
                if u.all_sentry:
                    height = folding.height(u)
                    gap = folding.clearance((*end, yaw), height)
                    if (gap is not None and gap <= 0) or folding.deck_collision(end):
                        nx = ny = 0.
                        self.actual_vel[name] = (0., 0.)
                        continue
                if passable(end, height) and not inside(end, SUPPLY[other(u.team)], .22) and all(
                        v is u or math.dist(end, v.pose[:2]) >= (.594 if u.all_sentry else .52) for v in g.units.values()):
                    u.pose = (*end, math.remainder(yaw+omega/HZ, math.tau))
                elif inertia:
                    nx = ny = 0.
                if inertia:
                    self.actual_vel[name] = nx, ny
                    # Average two 50 ms samples for the 10 Hz referee wattmeter.
                    self.accel_watts[name] += .5 * cfg.get('accel_power', 0.) * HZ * math.hypot(nx-ox, ny-oy)
        for name, u in g.units.items():
            self.max_displacement[name] = max(self.max_displacement[name],
                math.dist(u.pose[:2], mirror(START[u.slot][:2], u.team)))
        # Kinematic estimate only. A scenario wattmeter trace takes precedence.
        watts = {}
        if (g.tick+1) % 2 == 0:
            for name,u in g.units.items():
                vx, vy, wz = self.velocity[name]
                if inertia or u.all_sentry:
                    vx, vy = self.actual_vel[name]
                drive = (58 if u.wheel_legged else (35 if self.match_speed else 700))*(vx*vx+vy*vy)
                watts[name] = 8 + drive + 8*wz*wz
                if inertia:
                    # The planar backend approximates grade/drag as a fraction of drive power.
                    watts[name] += drive * cfg.get('slope_drag', 0.) + self.accel_watts[name]
                    self.accel_watts[name] = 0.
        g.step(self.impacts(), watts)
        if self.conditions:
            self.conditions.advance(g)

    def frame(self):
        g = self.game
        return dict(time=g.tick/HZ, control=g.control, gold=g.gold, winner=g.winner, reason='void' if self.void else g.reason,
                    owner=g.owner, progress=g.progress, traces=self.traces, robots={
                        n: dict(role='sentry' if u.role == 7 else 'infantry', model=u.model,
                                fold_rad=u.fold_rad if u.all_sentry else None,
                                height_m=folding.height(u) if u.all_sentry else None,
                                flywheel_fraction=self.spin[n] if u.all_sentry else None,
                                base_z=u.base_z, posture_ready=u.posture_ready, roof_clearance_m=u.roof_clearance_m,
                                pose=u.pose, hp=u.hp, max_hp=u.max_hp, ammo=u.ammo, heat=round(u.heat, 2),
                                damage=u.damage, shots=u.shots, hits=u.hits, deaths=u.deaths, weak=u.weak,
                                control_source=self.sources[n], command=self.velocity[n],
                                devices=self.devices.get(n), watts=round(u.watts,2), buffer=round(u.buffer,2),
                                offline=u.offline, missing=sorted(u.missing), ejected=u.ejected, yellow=u.yellow,
                                blind=u.hot or g.tick<u.blind_until, chassis_locked=g.tick<u.chassis_until,
                                intent=self.intents.get(n), active=sorted(u.active), cards=sorted(u.cards),
                                yaw=self.gimbal[n][0] if self.gimbal[n] else None,
                                pitch=self.gimbal[n][1] if self.gimbal[n] else None,
                                aim=self.aim[n], launcher=self.fire_state.get(n),
                                revive_s=max(0, u.revive_at-g.tick)/HZ)
                        for n, u in g.units.items()})


def record(arena, directory, ticks, measured=None):
    g = arena.game
    if arena.pregame:
        ready = arena.frame()
        ready['gold'] = dict.fromkeys(TEAMS, 0)
        (directory/'ready.json').write_text(json.dumps(ready,allow_nan=False))
    with (directory/'frames.jsonl').open('x') as frames, (directory/'referee.jsonl').open('x') as wire:
        for _ in range(ticks):
            if measured:
                arena.step(*measured())
            else:
                arena.step()
            if (arena.void or arena.operator or (arena.observed and g.tick % PERIOD == 1) or g.tick % 4 == 0
                    or g.events or arena.traces or g.winner or g.tick == ticks):
                frame = dict(arena.frame(), events=g.events)
                if arena.observed and g.tick % PERIOD == 1:
                    frame['observed'] = arena.observed
                print(json.dumps(frame, allow_nan=False), file=frames)
            # Integer phase accumulator yields exactly 1, 3 or 10 samples per second.
            immediate = [dict(robot=n, cmd=k, payload=b.hex()) for n,k,b in g.event_payloads()]
            warned = {e['robot'] for e in immediate if e['cmd']=='0x0104'}
            fields = {}
            for name, u in g.units.items():
                data = g.payloads(u)
                fields[name] = {}
                if u.offline:
                    continue
                for key, payload in data.items():
                    if key=='0x0104' and name in warned:
                        continue
                    hz = 1 if key in ('0x0001','0x0101','0x0104','0x0203') else 3 if key in ('0x0003','0x0204','0x0209') else 10
                    if g.winner or g.tick*hz//HZ != (g.tick-1)*hz//HZ:
                        fields[name][key] = payload.hex()
            immediate = [e for e in immediate if not g.units[e['robot']].offline]
            if immediate or any(fields.values()):
                print(json.dumps(dict(tick=g.tick, payloads=fields, events=immediate)), file=wire)
            if arena.void or g.winner:
                break
    if arena.operator:
        with (directory/'controls.json').open('x') as logs:
            json.dump(arena.operator.log, logs, indent=2)
    return dict(arena.frame(), realism=arena.profile, loadouts=g.loadouts, pregame_s=len(arena.pregame),
                rfid_height_mm=g.rfid_height_mm,
                warnings={t:list(data) for t,data in g.warning.items()},
                source_ticks=arena.operator.counts if arena.operator else {},
                disturbances=arena.conditions.counts if arena.conditions else {},
                launcher_ticks=arena.fire_counts, finished=bool(g.winner), max_displacement=arena.max_displacement,
                totals={t: g.totals(t) for t in TEAMS},
                damage_per_second={n: u.damage*HZ/max(1,g.tick) for n,u in g.units.items()})


def replay(directory, backend):
    template = Path(__file__).with_name('rmul_replay.html').read_text()
    with (directory/'frames.jsonl').open() as stream:
        data = dict(frames=list(map(json.loads, stream)), backend=backend, zones=ZONES,
                    supply=SUPPLY, bench=BENCH, terrain=overview())
    if (directory/'ready.json').exists():
        data['readyFrame'] = json.loads((directory/'ready.json').read_text())
    pregame = directory/'pregame.jsonl'
    data['pregame'] = list(map(json.loads,pregame.read_text().splitlines())) if pregame.exists() else []
    # Motion samples precede each physics step. Join by referee tick, never by row number.
    if (directory/'motion.csv').exists():
        import csv
        frames = {round(f['time']*HZ): f for f in data['frames']}
        with (directory/'motion.csv').open() as stream:
            for row in csv.DictReader(stream):
                frame = frames.get(int(row['tick']))
                if frame:
                    frame['robots'][row['robot']].update(speed=float(row['speed']), height=float(row['height']))
    raw = json.dumps(data, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
    with (directory/'replay.html').open('x') as output:
        if all(u.get('fold_rad') is not None for u in data['frames'][0]['robots'].values()):
            template = template.replace('双哨兵', '全过洞哨兵').replace(
                '1 号全向哨兵与 3 号步兵使用华南虎底盘，7 号使用轮腿底盘。', '自定义赛制，双方均为三台华南虎过洞哨兵。')
        output.write(template.replace('__MATCH__', raw))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--seed', type=int, default=27)
    parser.add_argument('--practice', action='store_true', help='allow manual sentries and skip preparation')
    parser.add_argument('--format', choices=('single','bo2','bo3'), default='single')
    parser.add_argument('--referee-script', type=Path, help='scenario with rulings, pauses or module states')
    parser.add_argument('--duration', type=int, default=300, help='shorter runs are unfinished probes')
    parser.add_argument('--gazebo', action='store_true')
    parser.add_argument('--match-speed', action='store_true', help='use competition speeds for route following')
    parser.add_argument('--nominal', action='store_true', help='headless sentry speed envelope from wheel_legged_v1.yaml')
    add_environment_args(parser)
    parser.add_argument('--all-sentry', action='store_true')
    parser.add_argument('--autonomy', action='store_true', help='role decisions on seats without weights')
    parser.add_argument('--robot-policy', action='append', default=[], metavar='ROBOT=JSON',
                        help='override one robot with a 3v3 actor, repeat for additional robots')
    control = parser.add_mutually_exclusive_group()
    control.add_argument('--keyboard', action='store_true', help='live single-seat control in a terminal')
    control.add_argument('--control-script', type=Path, help='replay a controls.json file')
    for team in TEAMS:
        parser.add_argument('--'+team+'-chassis', choices=('hp','power'), default='hp')
        parser.add_argument('--'+team+'-launcher', choices=('cooling','burst'), default='cooling')
        side = parser.add_mutually_exclusive_group()
        side.add_argument('--'+team+'-bt', choices=STYLES)
        side.add_argument('--'+team+'-policy-path', type=Path)
        side.add_argument('--'+team+'-team-policy', type=Path)
    args = parser.parse_args()
    if not 1 <= args.duration <= END//HZ:
        parser.error('duration must be 1..300 seconds')
    resolve_environment(parser, args)
    policies = {t: getattr(args, t+'_policy_path') for t in TEAMS if getattr(args, t+'_policy_path')}
    if args.all_sentry and (args.nominal or policies):
        parser.error('wheel-legged profiles are incompatible with --all-sentry')
    if args.all_sentry and not args.practice and (args.keyboard or args.control_script):
        parser.error('all sentries are autonomous, use --practice for takeover')
    if args.nominal and (args.gazebo or args.race):
        parser.error('--nominal is limited to headless simulations')
    teams = {t: getattr(args, t+'_team_policy') for t in TEAMS if getattr(args, t+'_team_policy')}
    robots = {}
    for item in args.robot_policy:
        name, _, path = item.partition('=')
        if name not in AGENTS or not path or name in robots:
            parser.error('use a unique ROBOT=JSON from '+', '.join(AGENTS))
        if name.endswith('_7') and name.split('_')[0] in policies:
            parser.error('conflicting sentry policies for '+name)
        robots[name] = Path(path)
    if args.format != 'single' and (args.duration != END//HZ or args.practice):
        parser.error('BO2/BO3 require full league rounds')
    try:
        schedule = scenarios(args.referee_script)
        if args.practice and any(k in ('timeout','official_pause','pre_forfeit') for rows in schedule.values()
                                 for events in rows.values() for k,_,_ in events):
            raise ValueError('preparation events require league mode')
        if args.control_script:
            Operator(args.control_script, league=not args.practice)
    except (ValueError, TypeError) as exc:
        parser.error(str(exc))
    loadouts = {t:(getattr(args,t+'_chassis'),getattr(args,t+'_launcher')) for t in TEAMS}
    trees = {t: getattr(args, t+'_bt') for t in TEAMS if getattr(args, t+'_bt')}
    if trees and not args.all_sentry:
        parser.error('sentry trees require --all-sentry')
    if args.all_sentry and any(v != ('hp', 'cooling') for v in loadouts.values()):
        parser.error('remove infantry loadouts for --all-sentry')
    base = args.output.resolve()
    if args.format != 'single':
        base.mkdir(parents=True, exist_ok=False)
    remaining = dict.fromkeys(TEAMS, 2)
    reports = []
    while True:
        number = len(reports)+1
        out = base if args.format == 'single' else base/f'game_{number:02d}'
        operator = (Operator(args.control_script, args.keyboard, league=not args.practice)
                    if args.keyboard or args.control_script else None)
        autonomy = args.autonomy or operator is not None or bool(robots)
        seed = args.seed+number-1
        arena = Arena(seed, policies, args.nominal, args.race, teams, robots=robots,
                      all_sentry=args.all_sentry, trees=trees,
                      operator=operator, autonomy=autonomy, realism=args.realism, loadouts=loadouts,
                      rfid_height_mm=args.rfid_height_mm, match_speed=args.match_speed)
        prepare(arena, schedule.get(number, {}), remaining)
        if args.practice:
            arena.pregame = []
        out.mkdir(parents=True, exist_ok=False)
        (out/'field.json').write_text(json.dumps(field_report(), indent=2))
        with operator or nullcontext():
            if args.gazebo:
                from rmul.gazebo_backend import run
                result = run(arena, out, args.duration*HZ)
            else:
                result = record(arena, out, args.duration*HZ)
        result.update(roster='all_sentry' if args.all_sentry else 'dual_sentry', trees=trees, seed=seed, backend='fortress' if args.gazebo else 'kinematic',
                      requested_realism=args.realism, nominal=args.nominal, race=args.race, practice=args.practice, autonomy=autonomy,
                      timeout_remaining=remaining.copy(), serial_frames=export_wire(out,arena),
                      robot_sha256={n: hashlib.sha256(p.read_bytes()).hexdigest() for n,p in robots.items()},
                      policy_sha256={t: hashlib.sha256(p.read_bytes()).hexdigest() for t,p in policies.items()},
                      team_sha256={t: hashlib.sha256(p.read_bytes()).hexdigest() for t,p in teams.items()})
        if args.match_speed:
            result['match_speed'] = True
        (out/'match_report.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        replay(out, result['backend'])
        print(result['time'], result['winner'] or 'unfinished', result['reason'], result['totals'], flush=True)
        reports.append(result)
        if args.format == 'single':
            break
        summary = series_result(reports, args.format)
        (base/'series.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
        if summary['finished']:
            break


if __name__ == '__main__':
    main()

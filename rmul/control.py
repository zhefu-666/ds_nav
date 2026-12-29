"""Local 3V3 operator. Only chassis and tactical choices enter the simulated arena."""
from collections import Counter
import json
import math
import os
import select
import shutil
import sys
import termios
import time
import tty

from rmul.rules_2027 import END, HZ, SUPPLY, TEAMS, ZONES, inside, other
from rmul.team_policy import ACTIONS, AGENTS, FEATURES

ZERO = (0., 0., 0.)
KEYS = dict(w='up', s='down', a='left', d='right', q='ccw', e='cw',
            z='engage', x='hold', c='flank', v='retreat_heal', p='auto')
KEYS[' '] = 'stop'
MOTION = {'up', 'down', 'left', 'right', 'ccw', 'cw'}


def autonomous(row, mask):
    """Fallback for robots without a policy. Decisions use the same observation as PPO."""
    if sum(mask) == 1:
        return ACTIONS[mask.argmax()]
    obs = dict(zip(FEATURES, row))
    infantry = obs['infantry']
    mid_supply = .45 <= obs['remaining'] <= .65
    behind = obs['control'] < obs['enemy_control']
    health_threshold = .45 if mid_supply or behind else .40
    if mask[3] and (obs['hp'] < health_threshold or
                    infantry and obs['ammo'] <= (.25 if mid_supply else .15)):
        return 'retreat_heal'
    # Infantry occupies its near high ground. Both sentries contest the centre.
    zone = 'near' if infantry else 'mid'
    if mask[1] and obs['heat'] >= .85:
        return 'flank'
    attack = obs['remaining'] <= .40 or behind
    if (mask[2] and not attack and obs[zone+'_here'] and
            obs[zone+'_owner'] > 0 and not obs[zone+'_enemy']):
        return 'hold'
    if mask[1] and (obs[zone+'_enemy'] or obs['mid_owner'] <= 0):
        return 'flank'
    return next(action for action, allowed in zip(ACTIONS, mask) if allowed)


class Operator:
    """One seat. The log is a replayable sequence of simulation ticks, never wall time."""
    def __init__(self, script=None, keyboard=False, opponent=None, *, league=False):
        self.league = league
        self.keyboard = keyboard
        self.events = {}
        self.log = []
        self.robot, self.command = None, 'auto'
        self.stop_tick = 0
        self.released = set()
        self.counts = {n: Counter() for n in AGENTS}
        if script is not None:
            events = json.loads(script.read_text())
            if not isinstance(events, list):
                raise ValueError('expected a list of control events')
            for e in events:
                if (not isinstance(e, dict) or set(e) != {'tick', 'robot', 'command'}
                        or type(e['tick']) is not int or not 0 <= e['tick'] < END
                        or e['robot'] not in AGENTS or e['command'] not in KEYS.values()):
                    raise ValueError(f'invalid control event {e}')
                if league and not e['robot'].endswith('_3'):
                    raise ValueError('league sentries are autonomous, use --practice for sentry takeover')
                if opponent is not None:
                    if opponent not in TEAMS:
                        raise ValueError('unknown opponent')
                    color, role = e['robot'].split('_')
                    if color != opponent and role != '7':
                        # Omni drive directions are map-relative. Wheel-legged commands are body-relative.
                        reverse = dict(up='down',down='up',left='right',right='left')
                        e['command'] = reverse.get(e['command'], e['command'])
                    e['robot'] = f'{opponent}_{role}'
                self.events.setdefault(e['tick'], []).append(e)

    def __enter__(self):
        if self.keyboard:
            self.fd = sys.stdin.fileno()
            if not os.isatty(self.fd):
                raise ValueError('--keyboard requires a terminal')
            self.attrs = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        self.start = None
        return self

    def __exit__(self, *_):
        if self.keyboard:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.attrs)
            print()

    def apply(self, tick, robot, command):
        if command != 'auto' and self.robot and self.robot != robot:
            self.released.add(self.robot)
        if command == 'auto':
            if self.robot == robot:
                self.released.add(robot)
                self.robot, self.command = None, 'auto'
            return
        self.robot, self.command = robot, command
        self.stop_tick = tick + HZ//4

    def poll(self, arena, realtime):
        tick = arena.game.tick
        self.released.clear()
        if self.command in MOTION and tick >= self.stop_tick:
            self.command = 'stop'
        if self.keyboard:
            if self.start is None:
                self.start = time.monotonic()
            if not realtime:
                time.sleep(max(0., self.start+tick/HZ-time.monotonic()))
            if tick % 4 == 0:
                self.display(arena)
            if select.select([self.fd], [], [], 0)[0]:
                keys = os.read(self.fd, 64)
                if not keys:
                    raise EOFError('terminal disconnected')
                for key in keys.decode(errors='ignore').lower():
                    if key in '123456':
                        if self.league and key not in '25':
                            continue
                        robot, cmd = AGENTS[int(key)-1], 'stop'
                    elif self.robot and key in KEYS:
                        robot, cmd = self.robot, KEYS[key]
                    else:
                        continue
                    self.log.append(dict(tick=tick, robot=robot, command=cmd))
                    self.apply(tick, robot, cmd)
        else:
            for event in self.events.get(tick, ()):
                self.log.append(event)
                self.apply(**event)
        if self.robot:
            u = arena.game.units[self.robot]
            if not u.active_robot or u.weak or tick < u.chassis_until:
                self.apply(tick, self.robot, 'auto')

    def display(self, arena):
        g = arena.game
        lines = [f'RMUL 3V3   {g.tick/HZ:5.1f} s   RED {g.control["red"]}   BLUE {g.control["blue"]}'
                 f'   {self.robot or "AUTO"}  {self.command if self.robot else ""}',
                 '联盟赛    2 红方步兵    5 蓝方步兵    哨兵全自动' if self.league else
                 '1/2/3 红方 全向哨兵/步兵/轮腿哨兵     4/5/6 蓝方 全向哨兵/步兵/轮腿哨兵',
                 'WASD 移动  Q/E 转向  空格 刹停  P 交还  Z/X/C/V 推进/驻守/侧翼/回补']
        if self.robot and (g.tick < g.units[self.robot].blind_until or g.units[self.robot].hot):
            print('\033[H\033[J裁判遮挡中', flush=True)
            return
        height = min(16, shutil.get_terminal_size().lines-13)
        seats = [(i,n) for i,n in enumerate(AGENTS, 1)
                 if not self.league or (self.robot and g.units[n].team == g.units[self.robot].team)]
        if height >= 8:
            board = []
            for j in range(height):
                row = []
                for i in range(48):
                    p = (i+.5)/4-6, 5-(j+.5)*8/height
                    row.append('+' if any(inside(p,r) for r in SUPPLY.values()) else
                               '.' if any(inside(p,r) for r in ZONES.values()) else ' ')
                board.append(row)
            for i,n in seats:
                x,y,_ = g.units[n].pose
                style = '7;93' if self.robot == n else '91' if i < 4 else '94'
                board[min(height-1,max(0,int((5-y)*height/8)))][min(47,max(0,int((x+6)*4)))] = (
                    f'\033[{style}m{i}\033[0m')
            lines.extend('  │'+''.join(row)+'│' for row in board)
        lines.append('    robot    source        intent          x       y    HP   ammo')
        for i,name in seats:
            u = g.units[name]
            lines.append(f'{"*" if self.robot==name else " "}{i}  {name:8} {arena.sources[name]:12}  '
                         f'{arena.intents.get(name,"-"):13} {u.pose[0]:6.2f} {u.pose[1]:7.2f} {u.hp:5} {u.ammo:5}')
        print('\033[H'+'\033[K\n'.join(lines)+'\033[J', flush=True)

    def resolve(self, arena, u, intent):
        """Return an intent and optional velocity. Never bypass mandatory game states."""
        n = u.name
        if n in self.released:
            return 'handoff', ZERO
        if n != self.robot:
            return intent, None
        if (not u.active_robot or u.weak
                or (not u.ammo and u.role == 3) or arena.game.tick < u.chassis_until):
            return intent, None
        arena.sources[n] = 'human' if self.keyboard else 'script'
        cmd = self.command
        if cmd in ACTIONS:
            return cmd, None
        if cmd == 'stop':
            return cmd, ZERO
        x,y,yaw = u.pose
        vx, vy = (cmd == 'right')-(cmd == 'left'), (cmd == 'up')-(cmd == 'down')
        omega = .45*((cmd == 'ccw')-(cmd == 'cw'))
        if u.wheel_legged:
            # Do not steer the differential chassis away from its tunnel centreline.
            omega = 0. if arena.lower(u) else omega-.45*vx
            forward, lateral = (.09 if arena.lower(u) else .20)*vy, 0.
            vx, vy = forward*math.cos(yaw), forward*math.sin(yaw)
        else:
            vx, vy = .25*vx, .25*vy
            forward = vx*math.cos(yaw)+vy*math.sin(yaw)
            lateral = -vx*math.sin(yaw)+vy*math.cos(yaw)
        # Reserve stopping distance under the standard simulation gate.
        end = x+vx*.6, y+vy*.6
        if (abs(end[0]) > 5.78 or abs(end[1]-1) > 3.78
                or inside(end, SUPPLY[other(u.team)], .22)
                or any(math.dist(end, v.pose[:2]) < .52 and math.dist(end, v.pose[:2]) < math.dist((x,y),v.pose[:2])
                       for v in arena.game.units.values() if v is not u)):
            return 'stop', ZERO
        return cmd, (forward, lateral, omega)

#!/usr/bin/env python3
"""Profile F physical fixture: paired tunnels or sequential CAD candidate goals."""
import argparse
import json
import math
from pathlib import Path
import sys

from geometry_msgs.msg import Twist
from std_msgs.msg import String

from sim_rm_arena_duel import Duel, OUT, PROFILES, ROBOTS, run


MANIFEST = json.loads((PROFILES / 'ordinary_navigation_cad_candidate.json').read_text())
TUNNELS = {'blue_1': (-4.1, 4.46, 0.), 'red_1': (4.1, -2.46, 0.)}


class ModeFixture(Duel):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.override = self.create_publisher(String, '/blue_1/control_mode', 10)
        self.manual = self.create_publisher(Twist, '/blue_1/manual_cmd_vel', 10)
        self.phase = None

    def update(self, msg):
        frame = json.loads(msg.data)
        if self.started is None:
            if not self.ready.get('blue_1'):
                return
            self.started = frame['time']
            self.navigate('blue_1', 'auto', (-4.55, 0., 0.))
        elapsed = frame['time'] - self.started
        if elapsed < 1.8:
            return
        mode = 'manual' if elapsed < 3.2 else 'estop'
        if mode != self.phase:
            self.phase = mode
            self.override.publish(String(data=mode))
            self.history.append(dict(mode=mode, time=frame['time']))
        command = Twist()
        command.linear.x = -.10
        self.manual.publish(command)


def assess_modes(monitor, fixture, profiles):
    checks = {}
    for mode, start, end, predicate in [('auto', .9, 1.7, lambda speed: speed > .02),
                                         ('manual', 2.5, 3.1, lambda speed: speed < -.05),
                                         ('estop', 3.35, 4.9, lambda speed: speed == 0.)]:
        rows = [row for row in monitor.telemetry if fixture.started is not None
                and start <= row['time'] - fixture.started <= end and 'blue_1' in row['commands']]
        checks[mode] = len(rows) >= 10 and all(predicate(row['commands']['blue_1'][0]) and
                                               row['commands']['blue_1'][1] == 0. for row in rows)
        if mode == 'estop':
            checks['physical_stop'] = bool(rows) and all(max(row['speed']['blue_1']) <= .05 for row in rows)
    checks['auto_canceled'] = any(row.get('reason') == 'external_control_mode' for row in fixture.history)
    return checks, monitor.graph(profiles)


class Fixture(Duel):
    def update(self, msg):
        frame = json.loads(msg.data)
        if not all(self.ready.get(name) and frame['robots'][name]['pose'] for name in self.routes):
            return
        if self.started is None:
            self.started = frame['time']
            self.arrivals = {name: [] for name in self.routes}
        for name, routes in self.routes.items():
            arrivals = self.arrivals[name]
            if name in self.active or len(arrivals) == len(routes):
                continue
            case = routes[len(arrivals)]
            if self.completed.get(name) == case['name']:
                pose = frame['robots'][name]['pose']
                target = case['target']
                arrivals.append(dict(name=case['name'], time=frame['time'],
                                     endpoint_m=math.dist(pose[:2], target[:2]),
                                     yaw_error_deg=abs(math.degrees(math.remainder(pose[2]-target[2], 2*math.pi)))))
            elif not arrivals or frame['time'] - arrivals[-1]['time'] > 3.1:
                self.navigate(name, case['name'], case['target'])


def assess(monitor, fixture, profiles):
    graph = monitor.graph(profiles)
    checks = dict(body_contact_free=not any(monitor.contacts.values()),
                  no_failures=not any(row.get('status') in ('FAILED', 'REJECTED') for row in fixture.history))
    for name, cases in fixture.routes.items():
        rows = [row for row in monitor.telemetry if row['robots'][name]['pose'] and name in row['joints']]
        arrivals = getattr(fixture, 'arrivals', {}).get(name, [])
        for arrival in arrivals:
            stopped = [row['speed'][name] for row in rows if 2 <= row['time'] - arrival['time'] <= 3]
            arrival['stopped'] = len(stopped) >= 19 and all(max(speed) <= .05 for speed in stopped)
        fixture.history.append(dict(robot=name, arrivals=arrivals))
        checks[name + '_targets'] = len(arrivals) == len(cases) and all(
            row['stopped'] and row['endpoint_m'] <= MANIFEST['ordinary_position_error_m'] and
            row['yaw_error_deg'] <= MANIFEST['ordinary_yaw_error_deg'] for row in arrivals)
        checks[name + '_vy_zero'] = bool(rows) and all(row['commands'].get(name, [0., 0.])[1] == 0. for row in rows)
        if name in fixture.tunnels and rows:
            def height(row):
                return .38 - min(row['joints'][name][side + '_leg_joint'] for side in ('left', 'right'))

            lane = [row for row in rows if 1.5 <= abs(row['robots'][name]['pose'][0]) <= 3.5]
            trigger = next((abs(row['robots'][name]['pose'][0])-3.5 for row in rows
                            if row['height_reference'].get(name, .38) < .38), None)
            margin = min((.2495 - height(row) for row in lane), default=-1.)
            peak = max((abs(row['commands'][name][0]) for row in lane), default=math.inf)
            checks[name + '_crouch'] = (trigger is not None and .48 < trigger <= .51 and margin > .001
                                         and peak <= .09 + 1e-8 and abs(height(rows[-1])-.38) < .002)
            fixture.history.append(dict(robot=name, trigger_m=trigger, vertical_margin_m=margin,
                                        peak_command=peak if lane else None, recovered_m=height(rows[-1])))
    return checks, graph


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=['tunnels', 'ordinary', 'modes'])
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--library', type=Path, default=OUT / 'build_isolated/libds_algorithm_sim_native.so')
    args = parser.parse_args()
    args.blue = args.red = 'F'
    if args.case == 'modes':
        args.duration = 5.
        sys.exit(not run(args, {'blue_1': 'F'}, {'blue_1': (-5., 0., 0.)}, ModeFixture, assess_modes))
    if args.case == 'tunnels':
        args.duration = 65.
        spawns = Fixture.tunnels = TUNNELS
        Fixture.routes = {name: [dict(name=direction, target=(math.copysign(.9, start[0]), start[1], 0.))]
                          for (name, start), direction in zip(TUNNELS.items(), ('west', 'east'))}
    else:
        args.duration = 145.
        spawns = {ROBOTS[0]: MANIFEST['cases'][0]['start']}
        Fixture.tunnels = {}
        Fixture.routes = {ROBOTS[0]: MANIFEST['cases']}
    sys.exit(not run(args, dict.fromkeys(spawns, 'F'), spawns, Fixture, assess))

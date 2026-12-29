"""Isolated Fortress crossing benchmark with two moving chassis and four parked."""
import argparse
import json
import math
from pathlib import Path

from rmul.local_motion_demo import Arena, HZ, advance, folding, select
from rmul.gazebo_backend import run


class Crossing(Arena):
    def __init__(self, assisted, tracked=False):
        super().__init__(all_sentry=True, match_speed=True, race=True)
        self.assisted = assisted
        self.tracker = None
        if tracked and assisted:
            from rmul.moving_tracks import Tracker
            self.tracker = Tracker()
        self.start, self.goal = self.paths['red_1'][:2]
        self.game.units['red_1'].pose = (*self.start, 0.)
        self.game.units['red_3'].pose = (-3.2, -2.48, 0.)
        self.index['red_1'] = 1
        self.last = (0., 0.)
        self.samples = []
        self.arrival = None

    def strategy(self, u, view):
        return 'hold', False

    def drive(self, u, intent):
        x, y, yaw = u.pose
        if u.name == 'red_3':
            v = (0., .52 if y < -.60 else 0.)
        elif u.name == 'red_1':
            p = (x, y)
            obs = self.game.units['red_3'].pose[:2]
            if self.arrival is None and math.dist(p, self.goal) < .06:
                self.arrival = self.game.tick/HZ
            cmd = super().drive(u, 'engage') if self.arrival is None else (0., 0., 0.)
            v = (cmd[0]*math.cos(yaw)-cmd[1]*math.sin(yaw),
                 cmd[0]*math.sin(yaw)+cmd[1]*math.cos(yaw))
            options = []
            if self.tracker is not None:
                tracks = self.tracker.update([(obs, .42)], self.game.tick/HZ)
                if any(v):
                    v, options = select(p, v, None, None, self.last, folding.height(u),
                                        gap=1.14, tracks=tracks)
            elif self.assisted and any(v):
                velocity = self.actual_vel['red_3']
                v, options = select(p, v, obs, velocity, self.last, folding.height(u),
                                    gap=math.hypot(.594, .594) + .15)
            self.last = v
            self.samples.append((p, obs, advance(p, v, .8), options))
        else:
            return (0., 0., 0.)
        return (v[0]*math.cos(yaw)+v[1]*math.sin(yaw),
                v[1]*math.cos(yaw)-v[0]*math.sin(yaw), 0.)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--tracked', action='store_true', help='estimate velocity from measured centers')
    args = parser.parse_args()
    root = args.output.resolve()
    pair = []
    folding.cad_heights()  # Keep one-time CAD sampling outside the synchronized simulation.
    for mode in ('baseline', 'assisted'):
        directory = root/mode
        directory.mkdir(parents=True, exist_ok=False)
        arena = Crossing(mode == 'assisted', args.tracked)
        result = run(arena, directory, 9*HZ, cleanup=False)
        frames = arena.samples
        steps = [math.dist(a[0], b[0]) for a,b in zip(frames, frames[1:])]
        distances = [math.dist(p,o) for p,o,*_ in frames]
        row = dict(arrived=arena.arrival is not None, seconds=arena.arrival or len(frames)/HZ,
                   minimum=min(distances), blocked=sum(d < .594 for d in distances),
                   length=round(sum(steps), 3), stopped=sum(d < .001 for d in steps)/HZ,
                   crossing=abs(frames[-1][1][1]-frames[0][1][1]), contacts=result['contacts'])
        print(mode, row, flush=True)
        (directory/'metrics.json').write_text(json.dumps(row, indent=2))
        pair.append(dict(row, frames=frames))
    template = Path(__file__).with_name('local_motion_demo.html').read_text()
    template = template[:template.index('<option')]+'<option value="cross">Gazebo 横穿</option>'+template[template.index('</select>'):]
    template = template.replace('20 Hz 运动学模拟 · 已知障碍速度 · 无底盘惯性', 'Fortress · 20 Hz 真值差分 · 停止含到达后等待').replace('拦截', '间距不足')
    template = template.replace('虚线圈为中心间距限制', '虚线圈为实验组预测筛选距离').replace('dot(o,86,', 'dot(o,152,')
    template = template.replace("间距不足 '+d.blocked+' 帧", "车身接触 '+(d.contacts.red_1?'有':'无')+'    最近 '+d.minimum.toFixed(2)+' m")
    template = template.replace('间距不足次数按帧计', '车身接触取自 Gazebo 传感器')
    template = template.replace('height="660"', 'height="1000"').replace('330*k+184', '500*k+250').replace('24,-150', '24,-218')
    if args.tracked:
        template = template.replace('20 Hz 真值差分', '20 Hz 真值中心追踪估速')
    (root/'index.html').write_text(template.replace('/*DATA*/', json.dumps(dict(cross=pair), allow_nan=False)))
    test = pair[1]
    if not (test['arrived'] and test['minimum'] >= .594 and not any(test['contacts'].values())
            and test['crossing'] > 1.4 and all(len(r['frames']) == 9*HZ for r in pair)
            and all(max(f[1][1] for f in r['frames']) > -1.48 or r['contacts']['red_1']
                    for r in pair)):
        raise SystemExit('NEEDS_FIX: inspect motion.csv, metrics.json and body contacts')

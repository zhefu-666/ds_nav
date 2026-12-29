"""RMUL 3V3 match lifecycle and offline referee transport. No hardware access."""
from collections import Counter
from contextlib import ExitStack
import json
import math
import struct

from rmul.rules_2027 import BENCH, END, HZ, SLOTS, SUPPLY, TEAMS, inside

MODULES = {'main', 'capacitor', 'speed', 'armor0', 'armor1', 'armor2', 'armor3'}
NAMES = {f'{t}_{s}' for t in TEAMS for s in SLOTS}


def scenarios(path):
    """Actions take effect at the start of the indicated zero-based playing tick."""
    rounds = {}
    if path is None:
        return rounds
    rows = json.loads(path.read_text())
    if not isinstance(rows, list):
        raise ValueError('expected a JSON list of referee events')
    for e in rows:
        if not isinstance(e, dict) or set(e) - {'game','tick','kind','target','value'}:
            raise ValueError(f'invalid referee event {e}')
        game, tick = e.get('game', 1), e.get('tick')
        kind, target, value = e.get('kind'), e.get('target'), e.get('value')
        if type(game) is not int or game < 1 or type(tick) is not int or not 0 <= tick < END:
            raise ValueError(f'invalid game/tick {e}')
        valid = False
        if target in NAMES:
            if kind == 'modules':
                valid = (tick % (HZ//2) == 0 and isinstance(value, list)
                         and all(m in MODULES for m in value) and len(value)==len(set(value)))
            elif kind == 'watts':
                valid = value is None or (type(value) in (float,int) and math.isfinite(value) and value >= 0)
            elif kind == 'coupled':
                valid = type(value) is bool
            elif kind == 'collision':
                valid = type(value) is int and value in range(4)
            elif kind in ('yellow','red'):
                valid = value is None
        elif kind == 'forfeit':
            valid = target in TEAMS and value is None
        elif kind == 'pre_forfeit':
            valid = tick == 0 and target in TEAMS and value is None
        elif kind in ('both','void'):
            valid = target is None and value is None
        elif kind in ('timeout','official_pause'):
            # For pauses tick is elapsed preparation time. Team requests precede the last 15s.
            valid = (tick % HZ == 0 and ((kind=='timeout' and target in TEAMS and tick < 165*HZ
                     and value is None) or (kind=='official_pause' and target is None
                     and tick < 180*HZ and type(value) is int and value > 0)))
        if not valid:
            raise ValueError(f'invalid referee event {e}')
        rounds.setdefault(game, {}).setdefault(tick, []).append((kind, target, value))
    for schedule in rounds.values():
        if any(kind == 'pre_forfeit' for kind, _, _ in schedule.get(0, ())):
            if sum(map(len, schedule.values())) != 1:
                raise ValueError('a pregame forfeit must be the only event for that game')
    return rounds


def prepare(arena, schedule, remaining):
    """Advance a virtual pregame clock without stepping a policy or publishing motion."""
    g = arena.game
    pauses = {}
    requested = False
    for tick, rows in sorted(schedule.items()):
        for kind, target, value in rows:
            if kind == 'timeout':
                if requested or not remaining[target]:
                    raise ValueError('team timeout budget exhausted or second request during same preparation')
                remaining[target] -= 1
                requested = True
                pauses.setdefault(tick//HZ, []).append((target, 120))
            elif kind == 'official_pause':
                pauses.setdefault(tick//HZ, []).append(('official', value))
            else:
                arena.incidents.setdefault(tick, []).append((kind, target, value))
    stages = []
    for phase, seconds in ((1,180),(2,15),(3,5)):
        if phase == 2:
            for team in TEAMS:
                entrants = [u for u in g.units.values() if u.team == team and not u.ejected]
                if len(entrants)<2:
                    raise ValueError('insufficient robots')
                for u in entrants:
                    if not inside(u.pose, SUPPLY[team]) or inside(u.pose, BENCH[team]):
                        raise ValueError(f'{u.name} is outside the start area')
                    u.hp = u.max_hp
        for elapsed in range(seconds):
            left = seconds-elapsed
            if phase == 1:
                for who, duration in pauses.get(elapsed, ()):
                    stages.extend([(phase, left, who)]*duration)
            stages.append((phase, left, None))
    arena.pregame = stages


def series_result(reports, mode):
    valid = [r for r in reports if r['finished'] and r['winner'] in (*TEAMS, 'draw')]
    wins = Counter(r['winner'] for r in valid)
    duration = sum(r['time'] for r in valid)
    if mode == 'bo3':
        finished = max(wins[t] for t in TEAMS) >= 2
    else:
        finished = len(valid) >= (2 if mode == 'bo2' else 1)
    winner = None
    if finished:
        winner = 'draw' if wins['red']==wins['blue'] else max(TEAMS, key=lambda t: wins[t])
    margin = sum(r['control']['red']-r['control']['blue'] for r in valid)
    return dict(mode=mode, finished=finished, winner=winner, wins=dict(wins), seconds=duration,
                control_margin_per_second=dict(red=margin/duration,blue=-margin/duration) if duration else {},
                damage_per_second={n:sum(r['robots'][n]['damage'] for r in valid)/duration
                                   for n in sorted(NAMES)} if duration else {},
                games=[dict(number=i+1, seed=r['seed'], time=r['time'], winner=r['winner'],
                            reason=r['reason'], control=r['control']) for i,r in enumerate(reports)])


def _table(poly):
    result = []
    for n in range(256):
        for _ in range(8):
            n = (n >> 1) ^ (poly if n & 1 else 0)
        result.append(n)
    return result


CRC8, CRC16 = _table(0x8c), _table(0x8408)


def packet(seq, cmd, data):
    """Communication protocol tables 1-2 through 1-4 and Appendix 1."""
    head = struct.pack('<BHB', 0xa5, len(data), seq & 255)
    check = 0xff
    for b in head:
        check = CRC8[check ^ b]
    frame = head + struct.pack('<BH', check, int(cmd,16)) + data
    check = 0xffff
    for b in frame:
        check = (check >> 8) ^ CRC16[(check ^ b) & 255]
    return frame + struct.pack('<H', check)


def export_wire(directory, arena):
    """Per-robot nominal regular-link stream, before any tactical observation loss."""
    folder = directory/'serial'
    folder.mkdir()
    count = Counter()
    with ExitStack() as stack:
        streams = {n:stack.enter_context((folder/(n+'.bin')).open('xb')) for n in arena.game.units}
        def send(n, cmd, payload):
            streams[n].write(packet(count[n], cmd, payload))
            count[n] += 1
        with (directory/'pregame.jsonl').open('x') as log:
            for i,(phase, left, pause) in enumerate(arena.pregame):
                data = struct.pack('<BHQ', phase*16+4, left, 0)
                print(json.dumps(dict(time=i-len(arena.pregame), phase=phase, remaining=left,
                                      pause=pause, cmd='0x0001', payload=data.hex())), file=log)
                for n in streams:
                    send(n, '0x0001', data)
        with (directory/'referee.jsonl').open() as log:
            for line in log:
                row = json.loads(line)
                for e in row['events']:
                    send(e['robot'],e['cmd'],bytes.fromhex(e['payload']))
                for n,fields in row['payloads'].items():
                    for cmd,data in fields.items():
                        send(n,cmd,bytes.fromhex(data))
    return dict(count)


def model_check(scene):
    """Inspect the generated SDF at its initial pose. No claim about battery or full travel."""
    from pathlib import Path
    import xml.etree.ElementTree as ET
    import numpy as np

    def transform(node):
        x,y,z,a,b,c = map(float, node.findtext('pose', '0 0 0 0 0 0').split())
        sa,sb,sc = np.sin([a,b,c])
        ca,cb,cc = np.cos([a,b,c])
        return np.array([[cc*cb, cc*sb*sa-sc*ca, cc*sb*ca+sc*sa,x],
                         [sc*cb, sc*sb*sa+cc*ca, sc*sb*ca-cc*sa,y],
                         [-sb, cb*sa, cb*ca,z],[0,0,0,1]])

    resources = Path(__file__).resolve().parents[1]/'src/simulation_integration/huananhu_sim_resources'
    vertices = json.loads((resources/'config/cad_support_vertices.json').read_text())
    tree = ET.parse(scene)
    result = {}
    for name in sorted(NAMES):
        m = tree.find(f"world/model[@name='{name}']")
        mass = sum(float(x.text) for x in m.iter('mass'))
        bounds = []
        for link in m.findall('link'):
            pose = transform(link)
            key = link.get('name')
            if key in vertices:
                bounds.extend(np.asarray(vertices[key]) @ pose[:3,:3].T + pose[:3,3])
                continue
            for part in link.findall('visual') + link.findall('collision'):
                shape = part.find('geometry')[0]
                tf = pose @ transform(part)
                if shape.tag == 'box':
                    half = abs(tf[:3,:3]) @ np.fromstring(shape.findtext('size'), sep=' ')/2
                elif shape.tag == 'cylinder':
                    axis = abs(tf[:3,2])
                    half = axis*float(shape.findtext('length'))/2 + np.sqrt(np.maximum(0,1-axis**2))*float(shape.findtext('radius'))
                elif shape.tag == 'sphere':
                    half = float(shape.findtext('radius'))
                elif shape.tag == 'mesh' and part.tag == 'visual':
                    continue
                else:
                    raise ValueError(f'unchecked geometry {shape.tag}')
                bounds.extend([tf[:3,3]-half,tf[:3,3]+half])
        size = np.ptp(bounds,axis=0)*1000
        plates = sum(v.get('name','') in {'armor_front', 'armor_back', 'armor_left', 'armor_right'} for v in m.iter('visual'))
        launchers = len(m.findall(".//visual[@name='barrel_17mm']"))
        result[name] = dict(sdf_mass_kg=round(mass,3), initial_mm=size.round(2).tolist(),
                            initial_within_600=bool(max(size)<=600), armor_count=plates,
                            launchers=launchers, sdf_within_28kg=mass<=28)
    return result

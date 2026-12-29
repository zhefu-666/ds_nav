"""Regression cases for the opt-in RMUL competition mode, using simulation time."""
import json
import math
from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rmul_2027 import BENCH, END, EXIT, HZ, League, START, SUPPLY, ZONES, inside, mirror
from sim_rmul_3v3 import Arena, clear, record


def advance(game, n):
    for _ in range(n):
        game.step()


def place(u, rect):
    u.pose = (*rect[:2], 0.)


def test_symmetry_and_loadouts():
    g = League()
    assert len(g.units) == 6 and g.control == {'red': 600, 'blue': 600}
    for name, u in g.units.items():
        assert inside(u.pose, SUPPLY[u.team]) and not inside(u.pose, BENCH[u.team])
        assert u.pose == mirror(START[u.slot], u.team)
        assert u.hp == {3:350, 7:400}[u.role]
        assert u.ammo == (750 if u.role == 7 else 0)
        assert u.role == (3 if u.slot == 3 else 7)
        assert u.model == ('wheel_legged_v1' if u.slot == 7 else 'huananhu_demo')
        assert name == f'{u.team}_{u.slot}'
    assert mirror(ZONES['R'][:2], 'blue') == pytest.approx(ZONES['B'][:2])
    assert clear((-.8, 1., .32), (.8, 1., .39))
    assert not clear((-2., 1.8, .38), (0., 1.8, .38))


def test_zone_progress_contest_grace_and_neutralization():
    g = League()
    r, b = g.units['red_7'], g.units['blue_7']
    place(r, ZONES['mid'])
    advance(g, 5*HZ)
    assert g.owner['mid'] == 'red' and g.control['blue'] == 600
    place(b, ZONES['mid'])
    advance(g, HZ)
    assert g.progress['mid'] == {'red': 5, 'blue': 0} and g.control['blue'] == 599
    r.pose = (-1., 3., 0.)
    advance(g, 2*HZ-1)
    assert 'mid' in r.active and 'mid' not in r.cards
    advance(g, 1+4*HZ)
    assert g.owner['mid'] is None and g.progress['mid']['blue'] == 0
    advance(g, 5*HZ)
    assert g.owner['mid'] == 'blue'
    b.pose = (1., 3., 0.)
    advance(g, 6*HZ)
    assert g.owner['mid'] is None


def test_independent_zones_and_no_double_capture():
    g = League()
    for n in ('red_1','red_3'):
        place(g.units[n], ZONES['R'])
    place(g.units['red_7'], ZONES['mid'])
    place(g.units['blue_3'], ZONES['B'])
    advance(g, HZ)
    assert g.progress['R']['red'] == 1
    advance(g, 5*HZ)
    assert g.control == dict(red=599, blue=598)


def test_dual_sentry_and_infantry_economy():
    g = League()
    omni, inf, wheel = (g.units['red_'+n] for n in '137')
    assert not g.buy(wheel, 10) and not g.buy(omni, 10) and not g.buy(inf, 1)
    assert g.buy(inf, 100) and not g.buy(inf, 110)
    assert g.buy(inf, 100) and g.gold['red'] == 0
    assert g.launch(omni, 25.) and omni.max_hp == 400 and omni.heat == 10
    assert (omni.ammo, wheel.ammo, wheel.heat) == (749, 750, 0)
    advance(g, 60*HZ)
    assert g.gold == dict(red=200, blue=400)
    advance(g, 180*HZ)
    assert g.gold == dict(red=1000, blue=1200)
    g.control['red'] = 200
    advance(g, HZ)
    assert g.gold['red'] == 1400


def test_revive_does_not_refill_ammo_or_unlock_weak():
    g = League()
    victim, attacker = g.units['blue_7'], g.units['red_7']
    place(victim, ZONES['mid'])
    victim.hp = 20
    assert g.launch(victim, 25.)
    g.step([(attacker, victim, 0, 25.)])
    assert (victim.hp, victim.heat, g.control['blue']) == (0, 0., 590)
    advance(g, 5*HZ-1)
    assert not victim.hp
    g.step()
    assert victim.hp == 80 and victim.weak and victim.ammo == 749
    assert not g.launch(victim, 25.) and not g.present['mid']
    assert not g.hit(attacker, victim, 0, 25.)
    advance(g, 30*HZ)
    assert victim.weak and g.hit(attacker, victim, 0, 25.) == 20
    place(victim, SUPPLY['blue'])
    advance(g, HZ)
    assert victim.hp == 160 and not victim.weak and g.launch(victim, 25.)
    victim.hp = 20
    g.hit(attacker, victim, 1, 25.)
    assert victim.revive_at-g.tick == 10*HZ


@pytest.mark.parametrize('gap,heal,ticks', [(200,132,67), (400,200,50)])
def test_comeback_thresholds(gap, heal, ticks):
    g = League()
    g.control['red'] -= gap
    u = g.units['red_7']
    u.hp = 100
    advance(g, HZ)
    assert u.hp == 100+heal
    u.hp = 1
    g.hit(g.units['blue_3'], u, 0, 13.)
    assert u.revive_at-g.tick == ticks


def test_heat_power_and_speed_limits():
    g = League()
    u = g.units['red_7']
    u.heat = 250.
    assert g.launch(u,25.) and not u.hot
    assert g.launch(u,25.) and u.hot and not g.launch(u,25.)
    g.step()
    assert u.heat == 270.
    g.step()
    assert u.heat == 267.
    advance(g, 178)
    assert u.heat == 0. and not u.hot
    assert g.launch(u,30.) and u.locked_until-g.tick == 20*HZ
    for _ in range(12):
        g.step(watts={u.name:200.})
    assert u.buffer == 0 and u.chassis_until - g.tick == 5*HZ
    assert not g.payloads(u)['0x0201'][-1] & 2


def test_tunnel_and_defense():
    g = League()
    u, attacker = g.units['red_7'], g.units['blue_7']
    u.pose = (-2.5, 4.46, 0.)
    advance(g, 59)
    place(u, EXIT['red'])
    g.step()
    assert u.cooling_rate(g.tick) == 45
    place(u, ZONES['B'])
    g.step()
    assert g.hit(attacker, u, 0, 12.) == 0
    assert g.hit(attacker, u, 0, 12.01) == 15
    assert g.hit(attacker, u, 0, 15.) == 0
    advance(g, 60*HZ)
    assert u.cooling_rate(g.tick) == 30
    place(u, SUPPLY['red'])
    g.step()
    place(u, ZONES['R'])
    g.step()
    place(u, EXIT['red'])
    g.step()
    assert u.cooling_rate(g.tick) == 30


@pytest.mark.parametrize('control,damage,hp,winner,reason',
                         [(0, 0, 0, 'red','control'),(600, 1, 0,'blue','damage'),
                          (600,0,1,'red','hp'),(600,0,0,'draw','draw')])
def test_winner_and_freeze(control, damage, hp, winner, reason):
    g = League()
    g.control['blue'] = control
    g.units['blue_3'].damage = damage
    g.units['blue_7'].hp -= hp
    g.tick = END if control else 123
    g.settle()
    assert (g.winner, g.reason) == (winner, reason)
    assert g.payloads(g.units['blue_7'])['0x0002'] == bytes([{'red':1,'blue':2,'draw':0}[winner]])
    with pytest.raises(RuntimeError):
        g.step()


def test_relative_protocol_fields():
    g = League()
    red, blue = g.units['red_7'], g.units['blue_7']
    place(red, ZONES['R'])
    advance(g, 6*HZ)
    r,b = g.payloads(red),g.payloads(blue)
    assert {k:len(v) for k,v in r.items()} == {
        '0x0001':11,'0x0003':24,'0x0101':8,'0x0104':3,'0x0201':17,'0x0202':14,'0x0203':12,'0x0204':7,'0x0208':8,'0x0209':6}
    assert r['0x0001'][:3] == struct.pack('<BH', 0x44, 294)
    assert struct.unpack_from('<HH', b['0x0003'], 20) == (599,600)
    assert struct.unpack_from('<I', r['0x0101'],4)[0] == 5<<16
    assert struct.unpack_from('<I', b['0x0101'],4)[0] == 10<<16
    assert r['0x0201'][0] == 7 and b['0x0201'][0] == 107
    assert struct.unpack('<IH',r['0x0209']) == (1<<11, 0)
    assert struct.unpack('<4H',r['0x0208']) == (750,0,200,0)


def test_six_robot_record_and_frequency(tmp_path):
    report = record(Arena(), tmp_path, 20*HZ)
    assert not report['finished'] and report['winner'] is None
    assert all(d > .5 for d in report['max_displacement'].values())
    samples = [json.loads(s)['payloads']['red_7'] for s in (tmp_path/'referee.jsonl').read_text().splitlines()]
    for key,hz in [('0x0001',1), ('0x0201',10), ('0x0209',3)]:
        assert sum(key in s for s in samples) == 20*hz
    assert all(math.isfinite(x) for x in report['damage_per_second'].values())


def test_nominal_speed_only_in_kinematics_and_all_three_zones(tmp_path):
    from sim_rmul_3v3 import replay
    arena = Arena(nominal=True)
    with pytest.raises(ValueError):
        arena.step({})
    result = record(arena, tmp_path, END)
    assert result['finished'] and result['time'] <= 300
    assert result['winner'] in ('red', 'blue', 'draw')
    events = [e for line in (tmp_path/'frames.jsonl').read_text().splitlines()
              for e in json.loads(line)['events']]
    assert {e[1] for e in events if e[0]=='control' and e[2]} == set(ZONES)
    assert {e[1] for e in events if e[0]=='tunnel'} == {'blue_7','red_7'}
    for name in ('blue_7','red_7'):
        u = arena.game.units[name]
        assert u.ammo + u.shots == 750
    replay(tmp_path, 'kinematic')
    assert '__MATCH__' not in (tmp_path/'replay.html').read_text()


def test_simultaneous_fatal_hits_and_no_time_extension():
    g = League()
    a, b = g.units['red_7'], g.units['blue_7']
    a.hp = b.hp = 20
    g.control.update(red=10,blue=10)
    g.step([(a,b,0,15.), (b,a,0,15.)])
    assert g.winner == 'draw' and not a.hp and not b.hp
    assert not g.launch(a, 25.)


@pytest.mark.parametrize('name,y,normal,fast', [
    ('red_1', 0., .28, 1.5), ('red_3', 0., .28, 1.5),
    ('red_7', 0., .20, 1.2), ('red_7', 4.46, .09, .35)])
def test_match_speed_route_limits(name, y, normal, fast):
    for arena, cap, gain, yaw_limit in ((Arena(), normal, 1.5, .5),
                                        (Arena(match_speed=True), fast, 2.5, 1.8)):
        u = arena.game.units[name]
        u.pose = (-3., y, 0.)
        for dist in (2., .1):
            arena.paths[name] = [(-3.+dist, y)]
            assert arena.drive(u, 'route') == pytest.approx((min(cap, gain*dist), 0., 0.))
        if u.wheel_legged:
            u.pose = (-3., y, -1.)
            assert arena.drive(u, 'route') == pytest.approx((0., 0., yaw_limit))


def test_match_speed_omni_power():
    a = Arena(match_speed=True, autonomy=True)
    names = ('red_1', 'red_3', 'blue_1', 'blue_3')
    starts = {n: a.game.units[n].pose for n in names}
    peak = dict.fromkeys(names, 0.)
    for _ in range(12*HZ):
        a.step()
        assert not any(e[0] == 'power_cut' and e[1] in names for e in a.game.events)
        for n in names:
            peak[n] = max(peak[n], a.game.units[n].watts)
    for n in names:
        assert a.game.units[n].pose != starts[n] and peak[n] == pytest.approx(86.75)


def test_match_speed_race_waits_for_compression():
    a = Arena(race=True, match_speed=True)
    name = 'red_7'
    seen_motion = False
    for _ in range(2*HZ):
        a.step()
        vx = a.velocity[name][0]
        if a.leg_height[name] >= .21:
            assert vx == 0.
        assert abs(vx) <= .35
        seen_motion |= vx > 0.
    assert seen_motion


def test_race_opening_and_early_return_crouch():
    a = Arena(race=True)
    names = {'red_7', 'blue_7'}
    crossed, reached = set(), set()
    for _ in range(13*HZ):
        a.step()
        crossed.update(e[1] for e in a.game.events if e[0] == 'tunnel')
        for name in names:
            u = a.game.units[name]
            if 'mid' in u.cards:
                reached.add(name)
            vx, vy, omega = a.velocity[name]
            assert vy == 0 and abs(vx) <= 1.2 and abs(omega) <= 2.
            x, y = mirror(u.pose[:2], u.team)
            if -3.5 <= x <= -1.5 and y > 4.06:
                assert a.leg_height[name] <= .21
    assert crossed == reached == names
    u.pose = mirror((-.72, 4.15, 0.), u.team)
    assert a.lower(u) and not Arena().lower(u)


@pytest.mark.parametrize('race,compression,cap,yaw',
                         [(False, 0., .3, .5), (True, 0., 1.2, 2.), (True, .18, .54, 2.)])
def test_wheel_limits_retain_feedback_interlock(race, compression, cap, yaw):
    from sim_wheel_legged_adapter import Drive
    spec = Arena(race=True).spec
    drive = Drive(spec, **({'motion_limits': (1.2, 2., 1.2, 5.)} if race else {}))
    for i in range(25):
        now = .05*i
        drive.joints(['left_leg_joint', 'right_leg_joint'], [compression]*2, now)
        drive.twist(2., 0., 3., now)
        drive.step(now, .05)
    assert (drive.velocity, drive.omega) == pytest.approx((cap, yaw))
    drive.twist(2., 0., 3., now+.21)
    wheels, _, _, ready = drive.step(now+.21, .05)
    assert not ready and wheels == (0., 0.)


def test_team_mask_symmetry_and_terminal_reward():
    import numpy as np
    from rmul_team_env import TeamEnv
    env = TeamEnv('ideal')
    obs, mask = env.reset(11)
    assert obs.shape == (6, 37) and mask.shape == (6, 4)
    np.testing.assert_allclose(obs[:3], obs[3:])
    np.testing.assert_array_equal(mask[:3], mask[3:])
    np.testing.assert_array_equal(obs[:3,:3], np.eye(3))
    np.testing.assert_array_equal(obs[:3,9], [1, 0, 1])
    assert mask.argmax(1).tolist() == [0]*6
    mask[:] = True
    with pytest.raises(ValueError):
        env.step([2, 0, 0]*2)
    env.arena.game.control['red'] = 0
    _, rewards, done = env.step([0]*6)
    assert done and env.arena.game.tick == 1
    assert rewards.tolist() == [-8.]*3 + [8.]*3
    with pytest.raises(RuntimeError):
        env.step([0]*6)


def test_race_gate_acceleration_and_emergency_stop(monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock
    import sim_command_gate as gate
    node = SimpleNamespace(mode='auto', command=(3., 0., 3.), command_at=10., last=9.95,
                           output=gate.Twist(), pub=Mock(), status=Mock(), valid=True,
                           valid_at=10., upright=True, posture_ready=True, posture_at=10.,
                           healthy_at=dict(base=10., imu=10., joints=10.), contact_at=0.,
                           motion_limits=(1.2, 2., 1.2, 5.))
    monkeypatch.setattr(gate, 'time', SimpleNamespace(monotonic=lambda: 10.))
    gate.CommandGate.tick(node)
    assert (node.output.linear.x, node.output.angular.z) == pytest.approx((.06, .25))
    for attr, value, reason in [('contact_at', 10., 'body_contact_stop'),
                                ('posture_ready', False, 'posture_not_ready'),
                                ('upright', False, 'tilt_or_sensor_stale'),
                                ('command_at', 9., 'command_timeout'),
                                ('valid_at', 9., 'localization_invalid_or_stale')]:
        previous = getattr(node, attr)
        setattr(node, attr, value)
        node.command = (1., 0., 1.)
        node.output.linear.x = 1.
        gate.CommandGate.tick(node)
        assert node.command is None and node.output == gate.Twist()
        assert node.status.publish.call_args.args[0].data == reason
        setattr(node, attr, previous)


def firing_lane(**kwargs):
    from sim_rmul_3v3 import sight
    a = Arena(**kwargs)
    shooter, target = a.game.units['red_7'], a.game.units['blue_7']
    shooter.pose, target.pose = (-.8, 1., 0.), (.8, 1., math.pi)
    view = sight(a.game, shooter)
    assert view[0] is target
    poses = {n: u.pose for n, u in a.game.units.items()}
    feedback = {shooter.name: dict(gimbal_yaw_joint=view[1], gimbal_pitch_joint=-view[2],
                                   left_leg_joint=0., right_leg_joint=0.)}
    return a, shooter, target, poses, feedback


def test_measured_gimbal_required_no_ideal_fallback():
    a, shooter, target, poses, feedback = firing_lane()
    sample = feedback[shooter.name]
    for values, expected in [(None, 'feedback'), ({}, 'feedback'),
                             ({'gimbal_yaw_joint': math.nan}, 'feedback'),
                             ({'left_leg_joint': .12}, 'feedback'),
                             ({'gimbal_yaw_joint': 1.1}, 'tracking'),
                             ({'gimbal_pitch_joint': -sample['gimbal_pitch_joint']}, 'tracking')]:
        a.step(poses, None if values is None else {shooter.name: sample | values if values else {}})
        assert a.fire_state[shooter.name] == expected
        assert not a.flight and not shooter.shots and not shooter.heat and shooter.ammo == 750
    a.step(poses, feedback)
    assert shooter.shots == 1 and shooter.ammo == 749 and target.hp == target.max_hp
    assert a.fire_state[shooter.name] == 'fired'
    assert a.traces[0][1][0] == pytest.approx(-.65, abs=.001)
    assert list(a.game.event_payloads()) == [('red_7', '0x0207', struct.pack('<BBBf', 1, 1, 0, 25.))]
    a.step(poses, feedback)
    assert shooter.hits == 1 and target.hp == 380 and not a.flight
    (name, cmd, data), = a.game.event_payloads()
    assert (name, cmd) == ('blue_7', '0x0206')
    plate, sequence, x, y = struct.unpack('<BHhh', data)
    assert (plate, sequence) == (0, 1) and 0 <= x <= 140 and 0 <= y <= 55
    assert a.fire_state[shooter.name] == 'cooldown'


def test_no_hit_after_target_moves_or_projectile_blocked():
    a, shooter, target, poses, feedback = firing_lane()
    a.step(poses, feedback)
    poses[target.name] = (.8, 1.5, math.pi)
    a.step(poses, feedback)
    assert not shooter.hits and target.hp == 400
    # A teammate crossing the shot, even after departure, absorbs it.
    ally = a.game.units['red_3']
    ally.pose = (.1, 1., 0.)
    a.flight = [(shooter, (-.5, 1., .395), (25., 0., 0.))]
    assert not list(a.impacts()) and not a.flight
    # Wall in front of a target, inside one referee step.
    target.pose = (-.95, 1.8, math.pi)
    a.flight = [(shooter, (-2., 1.8, .395), (25., 0., 0.))]
    assert not list(a.impacts()) and not a.flight and not a.traces


def test_gimbal_slew_and_flight_use_actual_angles():
    a, shooter, target, poses, feedback = firing_lane()
    a.aim[shooter.name] = (1., -.16)
    a.update_gimbal(shooter, None)
    assert a.gimbal[shooter.name] == pytest.approx((.20, -.10))
    # A small admissible offset must move the projectile away from the nominal centre.
    feedback[shooter.name]['gimbal_yaw_joint'] = .025
    a.step(poses, feedback)
    assert a.traces[0][2][1] > 1.02
    a.step(poses, feedback)
    assert target.hit_sequence == 1 and shooter.hits == 1


def test_dual_sentry_protocol_and_independent_damage():
    g = League()
    omni, target = g.units['red_1'], g.units['blue_1']
    assert g.launch(omni, 25.)
    assert list(g.event_payloads()) == [(omni.name, '0x0207', struct.pack('<BBBf', 1, 1, 0, 25.))]
    assert g.hit(omni, target, 1, 16., (70, 25)) == 20
    assert not g.hit(omni, target, 1, 16., (70, 25))
    target.protected_until = 10
    assert not g.hit(omni, target, 2, 16., (70, 26))
    packets = [struct.unpack('<BHhh', data) for _, k, data in g.event_payloads() if k == '0x0206']
    assert packets == [(1, 1, 70, 25), (2, 2, 70, 26)]
    assert g.payloads(target)['0x0201'][0] == 101
    assert g.payloads(omni)['0x0201'][0] == 1
    assert struct.unpack('<8x3H', g.payloads(omni)['0x0202']) == (60,10,0)
    assert struct.unpack('<4H', g.payloads(omni)['0x0208']) == (749,0,200,0)
    hp = struct.unpack('<4Hh7H', g.payloads(target)['0x0003'])
    assert (hp[0],hp[2],hp[5]) == (380,350,400)


def test_shot_records_immediate_and_exactly_once(tmp_path):
    report = record(Arena(race=True), tmp_path, 24*HZ)
    wire = [json.loads(row) for row in (tmp_path/'referee.jsonl').read_text().splitlines()]
    frames = [json.loads(row) for row in (tmp_path/'frames.jsonl').read_text().splitlines()]
    for n, u in report['robots'].items():
        shots = [(r['tick'], bytes.fromhex(e['payload'])) for r in wire for e in r['events']
                 if e['robot'] == n and e['cmd'] == '0x0207']
        ticks = [round(f['time']*HZ) for f in frames if f['robots'][n]['launcher'] == 'fired']
        assert [tick for tick, _ in shots] == ticks and len(ticks) == u['shots'] > 0
        assert all(b-a >= 8 for a, b in zip(ticks, ticks[1:]))
        for _, data in shots:
            bullet, launcher, _, speed = struct.unpack('<BBBf', data)
            assert (bullet, launcher, speed) == (1, 1, 25.)


def test_old_or_future_joint_samples_cannot_fire():
    from types import SimpleNamespace
    from sim_rmul_gazebo import Field
    a, shooter, target, poses, feedback = firing_lane()
    field = SimpleNamespace(stamps={'red_7': 2.}, joints=feedback, joint_stamps={})
    assert not Field.fresh_joints(field)
    for t in (1.8, 2.2, math.nan):
        field.joint_stamps['red_7'] = t
        a.step(poses, Field.fresh_joints(field))
        assert a.fire_state[shooter.name] == 'feedback' and not shooter.shots
    field.joint_stamps['red_7'] = 1.99
    a.step(poses, Field.fresh_joints(field))
    assert shooter.shots == 1


def test_chassis_takeover_timeout_switch_and_release(tmp_path):
    from rmul_control import Operator
    log = tmp_path/'input.json'
    log.write_text(json.dumps([
        dict(tick=0, robot='red_3', command='right'),
        dict(tick=6, robot='blue_3', command='hold'),
        dict(tick=7, robot='blue_3', command='auto')]))
    a = Arena(autonomy=True, operator=Operator(log))
    for i in range(5):
        a.step()
        assert a.sources['red_3'] == 'script' and list(a.sources.values()).count('script') == 1
        assert a.velocity['red_3'][1] == pytest.approx(.25)
    a.step()
    assert a.velocity['red_3'] == (0.,0.,0.) and a.intents['red_3']=='stop'
    a.step()
    assert a.sources['blue_3']=='script' and a.intents['red_3']=='handoff'
    a.step()
    assert a.intents['blue_3']=='handoff' and a.velocity['blue_3']==(0.,0.,0.)
    a.step()
    assert set(a.sources.values())=={'rules'}
    assert all(math.hypot(*a.velocity[n][:2])>0 for n in ('red_3','blue_3'))


def test_control_limits_and_opponent_mirroring(tmp_path):
    from rmul_control import Operator
    log = tmp_path/'input.json'
    log.write_text(json.dumps([dict(tick=0, robot='blue_1', command='left'),
                               dict(tick=2, robot='blue_7', command='up')]))
    op = Operator(log, opponent='red')
    assert op.events[0][0] == dict(tick=0,robot='red_1',command='right')
    assert op.events[2][0] == dict(tick=2,robot='red_7',command='up')
    a = Arena(operator=op)
    a.step()
    assert a.velocity['red_1'][1] == pytest.approx(.25)
    assert a.sources['red_1'] == 'script' and not a.game.units['red_1'].wheel_legged
    a.step()
    a.step()
    assert a.velocity['red_7'][1] == 0. and a.sources['red_7']=='script'
    a.game.units['red_7'].hp = 0
    a.step()
    assert not op.robot and a.velocity['red_7']==(0.,0.,0.)
    for invalid in [dict(tick=-1,robot='red_1',command='stop'),
                    dict(tick=0,robot='green_3',command='up'),
                    dict(tick=0,robot='red_7',command='launch')]:
        log.write_text(json.dumps([invalid]))
        with pytest.raises(ValueError):
            Operator(log)


def test_rule_autonomy_distinguishes_roles_and_supply():
    a = Arena(autonomy=True)
    g = a.game
    omni, infantry = g.units['red_1'], g.units['red_3']
    for u in (omni, infantry):
        u.ammo = 750 if u is omni else 100
        a.index[u.name] = len(a.paths[u.name])-1
        u.pose = (*a.paths[u.name][-1], 0.)
    place(g.units['blue_7'], ZONES['mid'])
    g.refresh()
    g.owner['R']='red'
    a.decide()
    assert a.orders['red_1']=='flank' and a.orders['red_3']=='hold'
    infantry.hp=30
    a.decide()
    assert a.orders['red_3']=='retreat_heal'


def test_autonomous_supply_attack_and_masks():
    import numpy as np
    from rmul.control import ACTIONS, FEATURES, autonomous

    base = dict(infantry=1, hp=1., ammo=1., remaining=.8, near_here=1,
                near_owner=1, mid_owner=1)
    for changes, expected in [
        (dict(hp=.35), 'retreat_heal'), (dict(hp=.42, enemy_control=1), 'retreat_heal'),
        (dict(remaining=.45, ammo=.20), 'retreat_heal'), (dict(ammo=.15), 'retreat_heal'),
        (dict(remaining=.65, hp=.44), 'retreat_heal'),
        (dict(remaining=.2, enemy_control=1), 'engage'), (dict(remaining=.4), 'engage'),
        (dict(enemy_control=1), 'engage'), ({}, 'hold'), (dict(heat=.85), 'flank'),
        (dict(near_enemy=1), 'flank'), (dict(mid_owner=0, near_here=0), 'flank'),
        (dict(infantry=0, wheel_sentry=1, mid_here=1, ammo=.1), 'hold'),
    ]:
        obs = {**base, **changes}
        row = np.array([obs.get(k, 0.) for k in FEATURES])
        for bits in range(1, 16):
            mask = np.array([bool(bits & (1 << i)) for i in range(4)])
            action = autonomous(row, mask)
            assert mask[ACTIONS.index(action)]
            if mask.all():
                assert action == expected


@pytest.mark.parametrize('team', ['red', 'blue'])
def test_huananhu_slot7_detour(team):
    from rmul.field import passable
    from rmul.gazebo_backend import _configure_routes

    arena = Arena()
    name = f'{team}_7'
    u = arena.game.units[name]
    _configure_routes(arena, dict.fromkeys(arena.paths, 'F'))
    assert arena.paths[name] == [mirror(p, team) for p in ((-.72, 4.46), (-.72, 1.8))]
    _configure_routes(arena, dict.fromkeys(arena.paths, 'B'))
    path = arena.paths[name]
    assert path == [mirror(p, team) for p in ((-4., -1.75), (-.72, -1.75), (-.72, 1.8))]
    start = u.pose[:2]
    for end in path:
        steps = math.ceil(math.dist(start, end) / .01)
        for i in range(steps + 1):
            point = tuple(a + (b-a)*i/steps for a, b in zip(start, end))
            assert passable(point, .43), point
        start = end

    arena.index[name] = 1
    u.pose = (*path[0], 0. if team == 'red' else math.pi)
    vx, _, omega = arena.drive(u, 'flank')
    assert vx > 0 and abs(omega) < 1e-9


def test_cleanup_stale_gazebo(tmp_path, monkeypatch):
    import os
    import signal
    from rmul import gazebo_backend as backend

    uid = os.getuid()
    gazebo = 'ign gazebo -r -s /tmp/arena.sdf'
    for pid, cmd in enumerate([
        gazebo, gazebo, gazebo, gazebo, 'ign gazebo -s other.sdf',
        'bash\0-c\0' + gazebo, '/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge\0config_file:=bridge.yaml',
        '/usr/bin/ign\0gazebo\0-s\0rmul_fidelity_verify/world.sdf',
        '/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge\0other.yaml',
        'ruby\0/usr/bin/ign\0gazebo\0-s\0rmul/world.sdf',
        'python3\0-B\0/home/liu/ds_nav/scripts/sim_rmul_gazebo.py\0--autonomy',
        'bash\0-c\0echo sim_rmul_gazebo.py',
    ], 10):
        proc = tmp_path/str(pid)
        proc.mkdir()
        (proc/'status').write_text(f'Uid: {uid + (pid == 12)} 0 0 0')
        (proc/'cmdline').write_bytes(cmd.encode() + b'\0')
    (tmp_path/'22').mkdir()  # exited before status read
    sent = []
    monkeypatch.setattr(backend, 'Path', lambda path: tmp_path if path == '/proc' else Path(path))
    monkeypatch.setattr(os, 'getpid', lambda: 10)
    monkeypatch.setattr(os, 'getppid', lambda: 11)
    monkeypatch.setattr(os, 'pidfd_open', lambda pid: os.open('/dev/null', os.O_RDONLY))
    monkeypatch.setattr(signal, 'pidfd_send_signal', lambda fd, sig: sent.append(sig))
    assert sorted(backend.cleanup_stale_gazebo(0)['terminated']) == [13, 16, 17, 19, 20]
    assert sent == [signal.SIGTERM]*5
    sent.clear()
    from unittest.mock import Mock
    poller = Mock()
    poller.poll.return_value = []
    monkeypatch.setattr(backend.select, 'poll', lambda: poller)
    assert sorted(backend.cleanup_stale_gazebo(0)['killed']) == [13, 16, 17, 19, 20]
    assert sent == [signal.SIGTERM]*5 + [signal.SIGKILL]*5


def test_seeded_observations_and_faults_preserve_truth():
    import numpy as np
    from rmul_team_env import TeamEnv, FEATURES_V2, inputs
    env=TeamEnv('stress')
    x,m=env.reset(6)
    assert x.shape==(6,45) and len(FEATURES_V2)==45
    assert not x[:,18:25].any() and not x[:,40].any()
    np.testing.assert_array_equal(x,env.observe()[0])
    np.testing.assert_array_equal(x,TeamEnv('stress').reset(6)[0])
    assert not np.array_equal(x,TeamEnv('stress').reset(7)[0])
    a=env.arena
    assert a.game.control=={'red':600,'blue':600}
    a.conditions.until['red_3'].update(drive=10,feed=10,link=10)
    a.step()
    assert a.velocity['red_3']==(0.,0.,0.) and a.fire_state['red_3']=='fault'
    assert a.velocity['red_7'][1]==0.
    a.conditions.noise['red_7']=(False,0.,0.,0.,0.)
    a.game.units['red_7'].pose=(-.8,1.,0.)
    a.game.units['blue_7'].pose=(.8,1.,math.pi)
    observed,_=inputs(a,'red')
    assert not observed[2,14:17].any() and observed[2,37]==0
    for _ in range(14):
        a.step()
    assert a.devices['red_3']['drive'] and a.devices['red_3']['feed']
    assert a.fire_state['red_3']!='fault'


def test_dual_sentry_scene_uses_cad_wheels_and_separate_leg_chassis(tmp_path):
    import xml.etree.ElementTree as ET
    from sim_rmul_gazebo import world, RESOURCES
    units = League().units
    profiles = {n: 'F' if u.wheel_legged else 'B' for n,u in units.items()}
    world(tmp_path, profiles, units)
    arena = ET.parse(tmp_path/'arena.sdf').find('world')
    wheel = ET.parse(RESOURCES.parent/'wheel_legged_description/models/wheel_legged_v1/model.sdf')
    for tree in (arena, wheel):
        assert not any(uri.text.startswith('model://') for uri in tree.iter('uri'))
        meshes = tree.findall('.//mesh/uri')
        assert meshes
        for uri in meshes:
            assert uri.text.startswith('file:///')
            assert Path(uri.text.removeprefix('file://')).is_file()
    assert arena.find("model[@name='rmul_2027']//mesh/uri") is not None
    for n,u in units.items():
        m = arena.find(f"model[@name='{n}']")
        assert m.find(".//visual[@name='barrel_17mm']") is not None
        assert m.find(".//visual[@name='barrel_42mm']") is None
        assert (m.find("link[@name='left_leg']") is not None) == u.wheel_legged
        if u.wheel_legged:
            assert m.find("link[@name='cad_base']") is None
        else:
            marks = [v for v in m.iter('visual') if v.get('name').startswith('slot_mark_')]
            assert len(marks) == u.slot
            for link in ('cad_base','wheel_1','wheel_2','wheel_3','wheel_4'):
                assert m.find(f"link[@name='{link}']/visual/geometry/mesh") is not None
                assert m.find(f"joint[@name='{link}_mount']/parent").text == 'chassis'


def test_huananhu_full_gimbal_mounts_and_inspection(tmp_path):
    import xml.etree.ElementTree as ET
    from sim_rmul_gazebo import RESOURCES, inspect_world, world
    from rmul.gazebo_backend import _FASTENER_TOKENS

    units = League().units
    world(tmp_path, {n: 'F' if u.wheel_legged else 'B' for n, u in units.items()}, units)
    inspect_world(tmp_path)
    report = json.loads((tmp_path/'inspection.json').read_text())
    assert set(report) == set(units)
    arena = ET.parse(tmp_path/'arena.sdf').find('world')
    assert not any(uri.text.startswith('model://') for uri in arena.iter('uri'))
    cad = ET.parse(RESOURCES/'models/huananhu_demo/model.sdf').find('model')
    counts = dict(yaw1=233, yaw1_motor_rotor=1, yaw2=44, yaw2_motor_rotor=4,
                  pitch1_crank=8, pitch1_rocker=80, pitch1_coupler=5,
                  gas_1_barrel=1, gas_2_barrel=1, pitch2_head=165)
    for name, result in report.items():
        assert result['armor_count'] == 4 and result['launchers'] == 1
        assert result['initial_within_600'] and result['sdf_within_28kg']
        model = arena.find(f"model[@name='{name}']")
        if units[name].wheel_legged:
            assert model.find("link[@name='pitch2_head']") is None
            continue
        assert result['sdf_mass_kg'] == 20.78
        assert model.findtext(".//visual[@name='barrel_17mm']/transparency") == '1'
        removed = 0
        for key, count in dict(counts, cad_base=922, **{f'wheel_{i}': 51 for i in range(1, 5)}).items():
            link = model.find(f"link[@name='{key}']")
            joint = model.find(f"joint[@name='{key}_mount']")
            parent = 'gimbal_pitch' if key == 'pitch2_head' else 'gimbal_yaw'
            if key not in counts:
                parent = 'chassis'
            else:
                assert float(link.findtext('inertial/mass', '0')) == 0
            assert joint.get('type') == 'fixed' and joint.findtext('parent') == parent
            assert joint.findtext('child') == key
            assert link.find('collision') is None
            meshes = link.findall('visual/geometry/mesh/uri')
            originals = cad.findall(f"link[@name='{key}']/visual/geometry/mesh/uri")
            assert len(originals) == count
            retained = [u for u in originals if not any(
                token in Path(u.text).name.lower() for token in _FASTENER_TOKENS)]
            assert len(meshes) == len(retained) > 0
            removed += count - len(meshes)
            for uri, original in zip(meshes, retained):
                assert uri.text.isascii() and uri.text.startswith('file:///')
                path = Path(uri.text.removeprefix('file://'))
                source = RESOURCES/'models'/original.text.removeprefix('model://')
                assert path.is_file() and path.samefile(source)
                if not source.name.isascii():
                    assert path.is_symlink()
        assert removed >= 800


@pytest.mark.parametrize('chassis,launcher,hp,power,cap,cool', [
    ('hp','cooling',350,75,88,24), ('hp','burst',350,75,230,14),
    ('power','cooling',300,90,88,24), ('power','burst',300,90,230,14)])
def test_infantry_loadouts(chassis, launcher, hp, power, cap, cool):
    g = League({'red':(chassis, launcher)})
    u = g.units['red_3']
    assert (u.hp,u.max_hp,u.power,u.capacity,u.cooling) == (hp,hp,power,cap,cool)
    assert g.units['blue_3'].hp == 350
    assert struct.unpack('<BB5HfB',g.payloads(u)['0x0201'])[2:7] == (hp,hp,cool,cap,power)


def test_main_offline_is_independent_of_packet_loss_and_pauses_revival():
    a = Arena(realism='league')
    g = a.game
    u = g.units['red_1']
    a.incidents[0] = [('modules',u.name,['main','armor1'])]
    for _ in range(HZ):
        a.step()
        assert not any(a.velocity[u.name]) and not u.cards and not u.enabled(g.tick)
    assert u.hp==380 and not g.hit(g.units['blue_7'],u,0,25.)
    assert g.payloads(u)['0x0201'][-1]==0
    u.hp = 5
    advance(g,HZ)
    assert not u.hp and u.deaths==1 and g.control['red']==590
    advance(g,3*HZ)
    assert u.revive_at-g.tick==5*HZ
    g.incident('modules',u.name,[])
    advance(g,5*HZ)
    assert u.hp and not u.offline


def test_module_outages_cause_codes_and_reconnect():
    g = League()
    u = g.units['blue_7']
    u.pose=(0,0,0)
    advance(g,2*HZ)
    g.incident('modules', u.name, ['speed','armor2','capacitor'])
    assert not g.launch(u,25.)
    advance(g,HZ//2)
    assert u.hp==392
    assert [b[0] for n,k,b in g.event_payloads() if k=='0x0206']==[0x12,0x20]
    g.incident('modules',u.name,[])
    assert g.launch(u,25.)
    g.incident('collision',u.name,1)
    assert u.hp==390 and list(g.event_payloads())[-1][2][0]==0x51
    assert not g.hit(g.units['red_7'],u,1,25.)


def test_cards_cumulative_blackout_floor_and_ejection():
    g = League()
    u = g.units['blue_3']
    ally = g.units['blue_7']
    g.penalty('yellow',u.name)
    assert u.hp==297 and u.blind_until==5*HZ and ally.hp==380
    assert g.payloads(u)['0x0104']==bytes([2,103,1])
    g.penalty('yellow',u.name)
    assert u.hp==192 and u.blind_until==10*HZ and ally.hp==360
    u.hp = 2
    g.penalty('both',None)
    assert u.hp==1 and u.yellow==2 and u.blind_until==12*HZ
    g.penalty('yellow',u.name)
    assert u.ejected and not u.hp and g.control['blue']==590
    assert g.warning['blue']==bytes([3,103,1])
    advance(g,20*HZ)
    assert not u.hp and not u.active and not g.buy(u,10)


def test_supply_exclusion_and_coupling_timers():
    g = League()
    u = g.units['red_7']
    place(u,SUPPLY['blue'])
    advance(g,3*HZ)
    assert u.yellow==0
    g.step()
    assert u.yellow==1 and u.chassis_until==g.tick+2*HZ
    advance(g,10*HZ)
    assert u.yellow==2 and u.hp==220
    advance(g,10*HZ)
    assert u.ejected and g.control['red']==590
    g.incident('coupled','blue_1',True)
    advance(g,10*HZ)
    assert g.units['blue_1'].yellow==0
    g.step()
    assert g.units['blue_1'].yellow==1
    g.incident('coupled','blue_1',False)
    advance(g,21*HZ)
    assert g.units['blue_1'].yellow==1


def test_match_schedule_limits_and_autonomy(tmp_path):
    from rmul_match import prepare, scenarios
    from rmul_control import Operator
    f=tmp_path/'events.json'
    f.write_text('[{"tick":40,"kind":"timeout","target":"red"}]')
    remaining={'red':2,'blue':2}
    a=Arena()
    schedule=scenarios(f)[1]
    prepare(a,schedule,remaining)
    assert a.game.tick==0 and not any(u.shots for u in a.game.units.values())
    assert len(a.pregame)==320 and a.pregame[-20]==(2,15,None) and a.pregame[-5]==(3,5,None)
    assert remaining['red']==1
    prepare(Arena(),schedule,remaining)
    with pytest.raises(ValueError):
        prepare(Arena(),schedule,remaining)
    for bad in ('{"tick":3300,"kind":"timeout","target":"red"}',
                '{"tick":1,"kind":"modules","target":"blue_3","value":["main"]}'):
        f.write_text('['+bad+']')
        with pytest.raises(ValueError):
            scenarios(f)
    f.write_text('[{"tick":0,"robot":"red_1","command":"up"}]')
    with pytest.raises(ValueError,match='autonomous'):
        Operator(f,league=True)
    assert Operator(f).events
    f.write_text('[{"tick":0,"robot":"red_3","command":"up"}]')
    assert Operator(f,league=True).events


def test_group_elimination_draw_and_void():
    from rmul_match import series_result
    def result(team):
        a=Arena()
        a.game.winner=team
        a.game.tick=END
        return dict(a.frame(),finished=bool(team),seed=4)
    red,blue,draw,void=map(result,['red','blue','draw',None])
    assert series_result([red,blue],'bo2')['winner']=='draw'
    assert not series_result([red,void,draw,blue],'bo3')['finished']
    won=series_result([red,void,draw,blue,blue],'bo3')
    assert won['winner']=='blue' and won['seconds']==1200
    a=Arena()
    a.incidents[3]=[('forfeit','red',None)]
    for _ in range(4):
        a.step()
    assert a.game.winner=='blue' and a.game.tick==3 and a.game.control['red']==0


def test_offline_wire_crc_and_phase_boundaries(tmp_path):
    from rmul_match import prepare, export_wire
    def crc(data, initial, poly):
        check = initial
        for b in data:
            check ^= b
            for _ in range(8):
                check = (check>>1) ^ (poly if check&1 else 0)
        return check
    a=Arena()
    prepare(a,{2:[('yellow','red_7',None)]},dict(red=2,blue=2))
    record(a,tmp_path,2*HZ)
    counts=export_wire(tmp_path,a)
    data=(tmp_path/'serial/red_1.bin').read_bytes()
    pos=seq=0
    phases=[]
    while pos<len(data):
        sof,length,index=struct.unpack_from('<BHB',data,pos)
        frame=data[pos:pos+length+9]
        assert index==seq%256 and sof==0xa5
        assert not crc(frame[:5],255,0x8c) and not crc(frame,65535,0x8408)
        if frame[5:7]==b'\x01\x00':
            phases.append(frame[7])
        pos+=len(frame)
        seq+=1
    assert seq==counts['red_1'] and pos==len(data)
    assert phases==[0x14]*180+[0x24]*15+[0x34]*5+[0x44]*2
    assert counts['red_1']==counts['blue_1']+1


def test_metric_field_and_tunnel_clearance():
    from rmul_field import RESOURCES, field_report, overview, passable
    manifest = RESOURCES.parent/'huananhu_sim_bringup/maps/prior_map_manifest.json'
    source = json.loads(manifest.read_text())['visual_sources'][0]
    info = field_report()
    assert {k:info[k] for k in source} == source
    assert info['bounds_m'] == [[-6.3,-3.3,-.02],[6.3,5.3,.5]]
    assert info['collisions'] == 18 and info['floor_m'] == .08 and info['center_m'] == .091
    assert len(overview()) > 0
    for team, side in info['sides'].items():
        assert side['clearance_m'] == .2495 and side['high_zone_m'] == .2816
        tunnel = mirror((-2.5,4.46),team)
        assert passable(tunnel,.20) and not passable(tunnel,.38)
        assert passable(tunnel,.2494) and not passable(tunnel,.2495)
        assert passable(mirror((-2.5,1.8),team),.38)
        assert not passable(mirror((-1.6,1.8),team),.38)
        assert not passable(BENCH[team][:2],.20)
        assert not passable(mirror((-5.95,1.),team),.20)


def test_pregame_forfeit_is_full_time_without_play(tmp_path):
    from rmul_match import prepare, scenarios
    f = tmp_path/'events.json'
    f.write_text('[{"tick":0,"kind":"pre_forfeit","target":"red"}]')
    a = Arena()
    prepare(a, scenarios(f)[1], dict(red=2,blue=2))
    result = record(a,tmp_path,END)
    assert result['winner']=='blue' and result['control']==dict(red=0,blue=600)
    assert result['time']==300 and all(u.hp==u.max_hp and not u.shots for u in a.game.units.values())


def test_league_display_and_disconnected_broadcast(capsys):
    from rmul_control import Operator
    a = Arena(realism='league')
    op = Operator(league=True)
    op.robot = 'red_3'
    op.display(a)
    output = capsys.readouterr().out
    assert 'red_3' in output and 'blue_3' not in output
    for _ in range(HZ):
        a.step()
    assert a.conditions.status('red_3',HZ)['link']
    a.incidents[HZ] = [('modules','red_3',['main'])]
    a.step()
    assert not a.conditions.status('red_3',HZ+1)['link']
    assert not any(a.conditions.latest['red_3'][1])


def test_wheel_legged_rfid_height_and_refresh():
    from rmul_2027 import effective_rfid_height_mm
    g = League(rfid_height_mm=95)
    u = g.units['red_7']
    assert effective_rfid_height_mm(u, 95) == 95
    u.pose = (.120, 1., 0.)
    u.compression = 0.
    assert effective_rfid_height_mm(u, 95) == 95
    g.refresh()
    assert 'mid' not in u.cards
    u.compression = .09
    assert effective_rfid_height_mm(u, 95) == pytest.approx(71.25)
    u.compression = .18
    assert effective_rfid_height_mm(u, None) is None
    assert effective_rfid_height_mm(u, 95) == 47.5
    assert effective_rfid_height_mm(u, 20) == 15
    g.refresh()
    assert 'mid' in u.cards
    infantry = g.units['red_3']
    infantry.compression = .18
    assert effective_rfid_height_mm(infantry, 95) == 95


@pytest.mark.parametrize('team', ['red', 'blue'])
def test_tunnel_roof_clearance_and_contact(team):
    from rmul_field import tunnel_clearance_m
    g = League()
    u = g.units[team+'_7']
    assert tunnel_clearance_m((0., 1.), .38) is None
    u.pose = mirror((-2.5, 4.46, 0.), team)
    assert tunnel_clearance_m(u.pose, .20) == pytest.approx(.0495)
    assert tunnel_clearance_m(u.pose, .38) == pytest.approx(-.1305)
    u.compression = .18
    g.supervision(u)
    assert u.roof_clearance_m == pytest.approx(.0495)
    assert not g.events and u.hp == u.max_hp
    u.compression = 0.
    contact = ('roof_contact', u.name, -130.5)
    for _ in range(HZ // 2 - 1):
        g.supervision(u)
    assert g.events == [contact] and u.hp == u.max_hp - 4
    g.supervision(u)
    assert g.events == [contact, contact] and u.hp == u.max_hp - 8
    u.compression = .18
    g.supervision(u)
    assert u.roof_contact_ticks == 0 and u.hp == u.max_hp - 8
    u.compression = 0.
    u.hp = 3
    g.supervision(u)
    assert g.events[-2:] == [contact, ('death', u.name, u.revive_at)]
    assert u.hp == 0 and u.deaths == 1
    g.supervision(u)
    assert u.roof_clearance_m is None and u.roof_contact_ticks == 0


def test_rfid_grid_stagger_dead_zone_and_two_second_grace():
    from rmul_2027 import reads_card
    from rmul_team_env import TeamEnv
    mid = ZONES['mid']
    assert reads_card((0,1),mid,100)
    assert reads_card((.120,1.070),mid,95)
    assert not reads_card((.120,1),mid,95)
    assert reads_card((.120,1),mid,None)
    assert not reads_card((1.51,1),mid,0)
    for team in SUPPLY:
        assert not reads_card(BENCH[team][:2],SUPPLY[team],55)
    with pytest.raises(ValueError):
        League(rfid_height_mm=float('nan'))
    env = TeamEnv('league',95)
    env.reset(3)
    g = env.arena.game
    u = g.units['red_3']
    u.pose = (0,1,0)
    g.refresh()
    assert 'mid' in u.cards
    u.pose = (.120,1,0)
    advance(g,2*HZ-1)
    assert 'mid' not in u.cards and 'mid' in u.active
    assert not struct.unpack('<IH',g.payloads(u)['0x0209'])[0] & (1<<13)
    g.step()
    assert 'mid' not in u.active


def test_folded_tunnel_attitude_margin():
    from rmul_2027 import attitude_height_margin_m
    assert attitude_height_margin_m(0., 0.) == 0.
    for sign in (-1, 1):
        assert attitude_height_margin_m(sign*math.pi/6, 0.) == pytest.approx(.08)
        assert attitude_height_margin_m(0., sign*math.pi/6) == pytest.approx(.065)
        g = League()
        u = g.units['red_7']
        u.pose, u.compression = (-2.5, 4.46, 0.), .18
        g.supervision(u)
        assert u.roof_clearance_m == pytest.approx(.0495)
        u.pitch_rad = sign*math.pi/6
        g.supervision(u)
        assert ('roof_contact', u.name, -30.5) in g.events


def test_rfid_drop_probability():
    from rmul_2027 import rfid_drop_probability
    def drop(speed, angle):
        return rfid_drop_probability(.03, speed, angle, .08, .08)
    assert drop(0, 0) < drop(1, 0) < drop(2, 0) < drop(2, math.pi/4) < drop(2, math.pi/2)
    assert drop(-2, -math.pi/6) == pytest.approx(.23)
    assert drop(100, 0) == .95
    assert rfid_drop_probability(-1) == 0.


@pytest.mark.parametrize('profile,hz,loss,gain', [
    ('league', 20, .01, .05), ('normal', 10, .03, .08),
    ('stress', 5, .10, .12), ('poor_link', 10, .05, .08),
])
def test_rfid_preset(profile, hz, loss, gain):
    g = Arena(realism=profile).game
    assert (g.rfid_period_ticks, g.rfid_loss, g.rfid_speed_gain, g.rfid_angle_gain) == (
        HZ//hz, loss, gain, gain)


def test_rfid_sample_period_and_grace_expiry():
    g = League(rfid_period_ticks=3)
    u = g.units['red_3']
    place(u, ZONES['mid'])
    advance(g, 2)
    assert not u.cards and 'mid' not in u.active
    g.step()
    assert u.cards == {'mid'}
    g.step()
    assert not u.cards and 'mid' in u.active
    u.pose = (0., 4., 0.)
    advance(g, 2*HZ-2)
    assert 'mid' in u.active
    g.step()
    assert 'mid' not in u.active


def test_rfid_seeded_motion_and_repeated_refresh():
    def trace(seed, dx, dy, repeat=False):
        g = League(rfid_seed=seed, rfid_loss=.1, rfid_speed_gain=.1, rfid_angle_gain=.4)
        u = g.units['red_3']
        place(u, ZONES['mid'])
        g.refresh()
        reads = []
        for i in range(80):
            u.pose = (dx*(i%2), 1+dy*(i%2), 0.)
            g.step()
            reads.append('mid' in u.cards)
            if repeat:
                g.refresh()
                assert ('mid' in u.cards) == reads[-1]
        return reads

    forward = trace(27, .1, 0.)
    assert forward == trace(27, .1, 0., repeat=True)
    assert forward != trace(28, .1, 0.)
    assert sum(trace(27, 0., .1)) < sum(forward) < sum(trace(27, 0., 0.))


@pytest.mark.parametrize('profile', ['ideal', 'league'])
def test_headless_acceleration_power_and_braking(profile):
    a = Arena(realism=profile)
    u = a.game.units['red_7']
    speed = .2
    a.drive = lambda robot, intent: (speed if robot is u else 0., 0., 0.)
    start = u.pose[0]
    a.step()
    if profile == 'ideal':
        assert u.pose[0] == start + speed/HZ
    else:
        assert a.actual_vel[u.name] == pytest.approx((2.5/HZ, 0.))
    a.step()
    accelerating = u.watts
    a.step()
    a.step()
    if profile == 'ideal':
        assert accelerating == u.watts == 8 + 58*speed**2
    else:
        assert a.actual_vel[u.name] == pytest.approx((speed*.98, 0.))
        assert accelerating > u.watts
        assert u.watts == pytest.approx(8 + 58*(speed*.98)**2*1.10)
    before = u.pose
    speed = 0.
    a.step()
    if profile == 'ideal':
        assert u.pose == before
    else:
        assert u.pose[0] > before[0]
        assert a.actual_vel[u.name][0] == pytest.approx(.2*.98 - 3.5/HZ)
        a.step()
        assert a.actual_vel[u.name] == (0., 0.)


@pytest.mark.parametrize('profile,delay', [('ideal', 0), ('league', 1), ('stress', 2)])
def test_feed_delay_and_seeded_scatter(profile, delay):
    def fire(seed):
        a, u, _, poses, feedback = firing_lane(realism=profile, seed=seed)
        for _ in range(delay):
            a.step(poses, feedback)
            assert a.fire_state[u.name] == 'feeding'
            assert not a.flight and not a.traces
            assert (u.shots, u.ammo, u.heat) == (0, 750, 0.)
        a.step(poses, feedback)
        assert a.fire_state[u.name] == 'fired'
        assert (u.shots, u.ammo, u.last_shot) == (1, 749, delay)
        speed = next(e[-1] for e in a.game.events if e[:2] == ('shot', u.name))
        _, start, end = next(t for t in a.traces if t[0] == u.name)
        from rmul.arena import GRAVITY
        vz = (end[2]-start[2])*HZ + .5*GRAVITY/HZ
        return speed-u.limit, math.asin(vz/speed)-a.gimbal[u.name][1]

    sample = fire(27)
    assert sample == fire(27)
    if profile == 'ideal':
        assert sample == pytest.approx((0., 0.))
    else:
        assert all(abs(v) > 1e-8 for v in sample)
        assert sample != fire(28)


def test_feed_fault_cancels_pending_shot_and_restarts_delay():
    a, u, _, poses, feedback = firing_lane(realism='league')
    a.step(poses, feedback)
    assert a.fire_state[u.name] == 'feeding'
    a.conditions.until[u.name]['feed'] = a.game.tick + 1
    a.step(poses, feedback)
    assert a.fire_state[u.name] == 'fault'
    a.step(poses, feedback)
    assert a.fire_state[u.name] == 'feeding' and not u.shots
    a.orders[u.name] = 'engage', False
    a.step(poses, feedback)
    assert u.shots == 1 and u.last_shot == 3


@pytest.mark.parametrize('profile', ['league', 'normal', 'stress', 'poor_link', 'mixed'])
def test_simulated_speed_scatter_respects_ceiling_without_disabling_penalty(profile):
    a = Arena(realism=profile, seed=27)
    u = a.game.units['red_7']
    speeds = [a.conditions.scatter(u.name, 0., u.limit)[1] for _ in range(256)]
    assert 0 < min(speeds) < max(speeds) <= u.limit
    assert a.game.launch(u, u.limit + .1)
    assert u.locked_until == a.game.tick + 15 * HZ


def test_team_defaults_and_environment_overrides():
    import argparse
    from rmul.conditions import add_environment_args, resolve_environment
    from learning.team_env import TeamEnv

    parser = argparse.ArgumentParser()
    parser.add_argument('--nominal', action='store_true')
    add_environment_args(parser)
    args = parser.parse_args([])
    resolve_environment(parser, args)
    env = TeamEnv()
    obs, _ = env.reset(27)
    assert env.arena.profile == args.realism == 'league'
    assert env.arena.race is args.race is True
    assert env.arena.game.rfid_height_mm is args.rfid_height_mm is None
    assert obs.shape == (6, 45)
    args = parser.parse_args(['--realism', 'ideal', '--no-race', '--rfid-height-mm', '55'])
    resolve_environment(parser, args)
    env = TeamEnv(args.realism, args.rfid_height_mm, race=args.race)
    assert env.reset(27)[0].shape == (6, 37)
    assert not env.arena.race and env.arena.game.rfid_height_mm == 55
    args = parser.parse_args(['--nominal'])
    resolve_environment(parser, args)
    assert not args.race
    with pytest.raises(SystemExit):
        resolve_environment(parser, parser.parse_args(['--rfid-height-mm', '101']))


@pytest.mark.parametrize('profile', ['normal', 'league'])
def test_camera_gates_decision_and_aim(profile):
    from rmul.arena import sight
    from rmul.team_policy import inputs
    a, u, target, poses, feedback = firing_lane(realism=profile, autonomy=True)
    feedback[u.name]['gimbal_yaw_joint'] = math.pi
    a.step(poses, feedback)
    assert a.observed[u.name]['enemy'] is None
    assert a.aim[u.name] == (0., 0.) and a.fire_state[u.name] == 'no_target'
    assert a.shoot(u, sight(a.game, u)) == 'no_target'
    assert not inputs(a, 'red')[0][2, 14:17].any()
    # A new camera sample after turning back into the firing lane.
    feedback[u.name]['gimbal_yaw_joint'] = 0.
    a.step(poses, feedback)
    a.step(poses, feedback)
    assert a.aim[u.name] != (0., 0.)
    assert a.fire_state[u.name] in ('feeding', 'fired')
    assert a.conditions.memory[u.name][target.name].pose != target.pose


@pytest.mark.parametrize('slot', [1, 3, 7])
def test_role_camera_and_seeded_pose(slot):
    from rmul.team_policy import inputs

    def sample(seed):
        a, _, target, _, _ = firing_lane(realism='league', seed=seed)
        u = a.game.units[f'red_{slot}']
        a.game.units['red_7'].pose, u.pose = u.pose, a.game.units['red_7'].pose
        a.gimbal[u.name] = math.radians(42), 0.
        c = a.conditions
        cfg = c.roles[u.name]
        infantry, sentry = c.roles['red_3'], c.roles['red_7']
        assert sentry == c.roles['red_1']
        for k in ('pose_sigma_m', 'yaw_sigma_rad', 'range_sigma_m'):
            assert infantry[k] > sentry[k] > 0
        assert infantry['memory_ticks'] < sentry['memory_ticks']
        a.extended = True
        row = inputs(a, 'red')[0][(1, 3, 7).index(slot)]
        assert row[38] == cfg['pose_sigma_m']
        assert row[3]*6 != u.pose[0] and row[6] != 0
        assert (target.name in c.memory[u.name]) == (slot != 3)
        assert row[14] == (slot != 3)
        assert inputs(a, 'red')[0][(1, 3, 7).index(slot)].tolist() == row.tolist()
        return row.tolist()

    assert sample(27) == sample(27)
    assert sample(27) != sample(28)


@pytest.mark.parametrize('slot', [3, 7])
def test_memory_decay_without_truth_updates(slot):
    from rmul.team_policy import inputs
    a, shooter, target, _, _ = firing_lane(realism='league')
    u = a.game.units[f'red_{slot}']
    shooter.pose, u.pose = u.pose, shooter.pose
    c = a.conditions
    a.gimbal = dict.fromkeys(a.gimbal, None)
    a.gimbal[u.name] = (0., 0.)
    original = a.observation(u)[1]
    assert original.confidence == 1.
    target.pose = (2., 1., 0.)
    a.gimbal[u.name] = (math.pi, 0.)
    ttl = c.roles[u.name]['memory_ticks']
    for age in range(1, ttl+2):
        a.game.tick = age
        c.advance(a.game)
        row = inputs(a, 'red')[0][(1, 3, 7).index(slot)]
        assert a.view(u) is None
        assert row[14] == pytest.approx(1-age/(ttl+1))
        if age <= ttl:
            assert a.observation(u)[1].pose == original.pose
        else:
            assert a.observation(u)[1] is None and not row[14:17].any()


def test_shared_contact_is_delayed_quantized_and_never_a_fire_solution():
    a, sender, target, _, _ = firing_lane(realism='league')
    receiver = a.game.units['red_3']
    c = a.conditions
    a.gimbal = dict.fromkeys(a.gimbal, None)
    a.gimbal[sender.name] = (0., 0.)
    assert a.observation(receiver)[1] is None
    assert c.share_period_ticks == HZ//10
    original = c.memory[sender.name][target.name]
    target.pose = (2., 1., 0.)
    for t in range(1, 4):
        a.game.tick = t
        c.advance(a.game)
        contact = a.observation(receiver)[1]
        assert a.view(receiver) is None
        if t == 1:
            assert contact is None and not c.shared_enemies[receiver.name]
            assert all(track.stamp == 0 for _, _, track in c.share_queue[receiver.name])
    assert contact.stamp == 0 and 0 < contact.confidence < 1
    assert contact.pose == tuple(round(v*2)/2 for v in original.pose[:2])
    assert not hasattr(contact, 'hp') and not hasattr(contact, 'ammo')


def test_camera_occlusion_and_ideal_compatibility(monkeypatch):
    from rmul.team_policy import inputs
    a, u, target, _, _ = firing_lane()
    a.gimbal[u.name] = (math.pi, 0.)
    assert a.view(u)[0] is target
    assert inputs(a, 'red')[0][2, 14] == 1
    a, u, _, _, _ = firing_lane(realism='league')
    monkeypatch.setattr('rmul.arena.clear', lambda start, end: False)
    assert a.view(u) is None and a.observation(u)[1] is None


def test_sparse_localization_and_dropped_team_packets():
    a, u, target, _, _ = firing_lane(realism='league')
    c = a.conditions
    c.cfg = dict(c.cfg, packet_loss=1.)
    receiver = a.game.units['red_3']
    a.gimbal = dict.fromkeys(a.gimbal, None)
    a.gimbal[u.name] = (0., 0.)
    pose, contact = a.observation(u)
    assert contact and target.name in c.memory[u.name]
    u.pose = (-.7, 1., .1)
    for tick in range(1, 6):
        a.game.tick = tick
        c.advance(a.game)
        assert a.observation(receiver)[1] is None
        assert not c.share_queue[receiver.name]
        assert (a.observation(u)[0] == pose) == (tick == 1)


def test_folding_cad_both_lanes_and_interlocks():
    from rmul import folding
    from rmul.arena import Arena
    from rmul.rules_2027 import mirror
    a = Arena(all_sentry=True, match_speed=True, race=True, realism='league')
    assert a.conditions.share_period_ticks == 0
    for u in a.game.units.values():
        assert not u.wheel_legged
        u.pose = mirror((-2.5, 4.46+folding.PROFILE['lane_body_center_y_m'], 0.), u.team)
        assert a.lower(u)
        a.update_posture(u, {})
        assert not u.posture_ready and a.shoot(u, None) == 'posture'
        for _ in range(64):
            a.update_posture(u, None)
        assert u.posture_ready and a.shoot(u, None) == 'posture'
        assert folding.height(u) == pytest.approx(.24446922)
        assert folding.clearance(u.pose, folding.height(u)) == pytest.approx(.00503078)
        u.roll_rad = .02
        assert folding.clearance(u.pose, folding.height(u)) < 0


def test_folding_tunnel_round_and_no_fire_under_roof():
    from rmul.arena import Arena
    from rmul.folding import STAND
    from rmul.rules_2027 import mirror
    a = Arena(all_sentry=True, match_speed=True, race=True, realism='league')
    under = set()
    for _ in range(380):
        a.step()
        for key in ('red_7','blue_7'):
            u = a.game.units[key]
            if u.roof_clearance_m is not None:
                under.add(key)
                assert u.roof_clearance_m > 0 and not u.shots
    assert under == {'red_7','blue_7'}
    for key in under:
        u = a.game.units[key]
        assert mirror(u.pose, u.team)[0] > -1. and u.fold_rad == pytest.approx(STAND)


def test_folding_ball_drag_and_convergence():
    from rmul.folding import advance
    def flight(steps):
        p, v = (0., 0., 1.), (25., 0., 0.)
        for _ in range(steps):
            p, v = advance(p, v, .2/steps)
        return p, v
    p, v = flight(20)
    assert 0 < p[0] < 5 and 0 < v[0] < 25 and p[2] < 1
    assert p == pytest.approx(flight(200)[0], abs=.0001)


def test_six_articulated_world(tmp_path):
    import xml.etree.ElementTree as ET
    from sim_rmul_gazebo import world, inspect_world
    units = League(all_sentry=True).units
    world(tmp_path, dict.fromkeys(units, 'B'), units)
    inspect_world(tmp_path)
    scene = ET.parse(tmp_path/'arena.sdf')
    for n in units:
        model = scene.find(f"world/model[@name='{n}']")
        assert model.find("joint[@name='pitch1_drive_joint']") is not None
        assert model.find("joint[@name='left_leg_joint']") is None
        assert model.find(".//sensor[@type='imu']") is not None
        assert all(link.findtext('gravity') == 'true' for link in model.findall('link'))
        assert f'/{n}/cad_pitch1_drive_joint' in (tmp_path/'bridge.yaml').read_text()

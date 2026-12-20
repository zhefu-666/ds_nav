"""Map, armor, arbitration and simulator namespace regressions."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_rm_arena_duel import MODEL, PROFILES, ROBOTS, SPAWNS, model_for, ros_args, scene
from sim_rm_referee import CAPTURE, Match, aim_at, require_isolation
from plugins import Profile
from wheel_legged import segment_clock


@pytest.fixture
def match():
    game = Match()
    blue, red = game.robots.values()
    blue.pose, red.pose = (-5., 0., 0.), (-4., 0., math.pi)
    blue.yaw = 0.
    return game


def test_prior_blocks_aimed_shot_but_consumes_ammo(match):
    blue, red = match.robots.values()
    blue.pose, red.pose = SPAWNS.values()
    blue.yaw, _ = aim_at(blue.pose, red.pose)
    assert match.fire('blue_1')['result'] == 'blocked'
    assert (red.hp, blue.damage, blue.ammo, blue.heat) == (400, 0, 99, 10)
    assert not match.prior.clear((-10, 0), (0, 0))


def test_miss_and_heat_interlock(match):
    blue, red = match.robots.values()
    blue.yaw = .3
    for _ in range(10):
        assert match.fire('blue_1')['result'] == 'miss'
    assert match.fire('blue_1')['result'] == 'hot'
    assert (blue.ammo, blue.heat, red.hp) == (90, 100, 400)
    match.step(1.)
    assert blue.heat == 88
    blue.ammo = 0
    assert match.fire('blue_1')['result'] == 'empty'


def test_damage_elimination_respawn(match):
    blue, red = match.robots.values()
    red.hp = 35
    red.yaw = 0.
    assert match.fire('blue_1')['hp'] == 10
    assert match.fire('blue_1')['damage'] == 10
    assert not red.alive and (blue.hits, blue.damage, blue.kills, blue.score) == (2, 35, 1, 35)
    match.step(4.95)
    assert match.fire('red_1')['result'] == 'unavailable'
    match.step(.05)
    assert red.alive and red.hp == 400 and red.heat == 0


def test_nearest_target_capture_and_heal(match):
    game = Match((*ROBOTS, 'red_2'), match.prior)
    blue, red, other = game.robots.values()
    blue.pose, red.pose, other.pose = (-5., 0., 0.), (-4., 0., 0.), (-4.5, 0., 0.)
    blue.yaw = 0.
    assert game.fire('blue_1')['target'] == 'red_2'
    game.step(.5)
    assert other.hp == 385
    blue.pose = (*CAPTURE, 0.)
    game.step(.5)
    red.pose = (*CAPTURE, 0.)
    game.step(.5)
    assert blue.zone_score == .5 and red.zone_score == 0
    with pytest.raises(ValueError):
        Match(('red_1', 'red_1'))
    with pytest.raises(ValueError):
        game.step(-.01)


def test_loopback_only(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '219')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    with pytest.raises(RuntimeError):
        require_isolation()
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    require_isolation()
    monkeypatch.setenv('ROS_DOMAIN_ID', '10')
    with pytest.raises(RuntimeError):
        require_isolation()


@pytest.mark.parametrize('red_profile', ['F', 'B'])
def test_disjoint_model_and_bridge_topics(tmp_path, red_profile):
    scene(tmp_path, dict(zip(ROBOTS, ('F', red_profile))))
    entries = yaml.safe_load((tmp_path / 'bridge.yaml').read_text())
    for field in ('ros_topic_name', 'gz_topic_name'):
        names = [row[field] for row in entries]
        assert len(names) == len(set(names)) and names.count('/clock') == 1
        assert all(topic == '/clock' or topic.split('/')[1] in ROBOTS for topic in names)
    world = ET.parse(tmp_path / 'arena.sdf').find('world')
    colors = set()
    for name in ROBOTS:
        model = world.find(f"model[@name='{name}']")
        assert all(topic.text.startswith(f'/{name}/') for topic in model.iter('topic'))
        colors.add(model.findtext("link/visual[@name='body_visual']/material/diffuse"))
        assert f'/sim/control_mode:=/{name}/control_mode' in ros_args(name)
        assert f'/sim/manual_cmd_vel:=/{name}/manual_cmd_vel' in ros_args(name)
    assert len(colors) == 2


def test_unchanged_mount_and_gimbal_envelope():
    sdf = model_for('blue_1', 'F', SPAWNS['blue_1'])
    urdf = ET.parse(MODEL / 'urdf/wheel_legged_v1.urdf').getroot()
    for model in (sdf, urdf):
        chassis = model.find("link[@name='chassis']")
        assert {item.get('name') for item in chassis.findall('visual') if item.get('name', '').startswith('armor')} == {
            'armor_front', 'armor_back', 'armor_left', 'armor_right'}
        for key, axis in [('yaw', '0 0 1'), ('pitch', '0 1 0')]:
            joint = model.find(f"joint[@name='gimbal_{key}_joint']")
            assert joint.get('type') == 'revolute'
            assert (joint.findtext('axis/xyz') or joint.find('axis').get('xyz')) == axis
    assert urdf.find("joint[@name='lidar_joint']/origin").get('xyz') == '0 0 .05'
    def position(link):
        return np.fromstring(sdf.findtext(f"link[@name='{link}']/pose"), sep=' ')[:3]
    assert position('lidar_mount') - position('chassis') == pytest.approx([0, 0, .05])
    barrel = sdf.find("link[@name='gimbal_pitch']/collision/geometry/cylinder")
    extent = float(barrel.findtext('length')) * math.sin(.18) + float(barrel.findtext('radius'))
    center = position('gimbal_pitch')[2] - .18
    assert 0 < center - extent < center + extent < .20 < .2495


def test_warped_reference_limits():
    profile = Profile(PROFILES / 'f_wheel_legged_sim.yaml')
    for distance in (.02, .2, .5, 1., 3.2):
        duration = max(.25, 1.875 * distance / profile.speed, math.sqrt(5.78 * distance / profile.acceleration))
        times, phase, rate, ramp = segment_clock(duration, (0., 0., 0.), (distance, 0., 0.), profile.speed, profile, 0)
        assert np.all(np.diff(times) > 0) and phase[-1] == pytest.approx(duration)
        fraction = phase / duration
        velocity = 30 * distance / duration * fraction**2 * (1-fraction)**2
        acceleration = 60 * distance / duration**2 * fraction * (1-fraction) * (1-2*fraction)
        assert np.max(velocity * rate[:, 0]) <= profile.speed
        assert np.max(abs(acceleration * rate[:, 0]**2 + velocity * ramp[:, 0])) <= profile.acceleration

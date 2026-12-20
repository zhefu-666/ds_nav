"""Profile F checks, using the same optional native test library as the A–E suite."""
import math
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
FRAMEWORK = ROOT / 'src/algorithm_framework/ds_navigation_executor'
SIM = ROOT / 'src/simulation_integration'
MODEL = SIM / 'wheel_legged_description'
PROFILES = ROOT / 'config/algorithm_framework/profiles'
sys.path[:0] = [str(FRAMEWORK), str(SIM / 'huananhu_sim_bridge/scripts')]

from contracts import Request, State, Trajectory
from plugins import Profile
from sim_wheel_legged_adapter import Drive, default_spec
from wheel_legged import WheelLeggedTracker


@pytest.fixture
def profile():
    return Profile(PROFILES / 'f_wheel_legged_sim.yaml')


def pose(x=0., y=0., yaw=0.):
    return State(x, y, yaw, 0., 0., 0.)


def straight(x, y, yaw=0., vx=0., vy=0.):
    samples = np.zeros((2, 8))
    samples[:, [0, 1, 2, 3, 6]] = [x, y, vx, vy, yaw]
    req = Request('test', 'goal', 1, 1, 'map', pose(), (x, y, yaw), 0, math.inf)
    traj = Trajectory(req, 'test', 0, 0, 25_000_000_000, np.array([0., 20.]), samples)
    traj.validate()
    return traj


def test_profile_and_legacy_discovery(profile):
    assert profile.data['plugins'] == dict(search='search_plugins:Smac', trajectory='plugins:Minco',
                                           controller='wheel_legged:WheelLeggedTracker')
    assert profile.robot_spec == yaml.safe_load(default_spec().read_text())
    assert profile.robot_spec['holonomic'] is False
    assert profile.robot_spec['max_vy'] == 0.
    assert isinstance(profile.plugin('controller', profile, None), WheelLeggedTracker)
    assert all('nav2' not in path.read_text().lower() for path in FRAMEWORK.glob('*.py'))
    for name in 'abcde':
        old = Profile(PROFILES / f'{name}_static_sim.yaml')
        assert old.robot_spec is None and not old.low_clearance_zones
        assert old.clearance == .61 and old.speed == .2


def test_relative_omni_spec_and_invalid_zones(tmp_path, profile):
    data = yaml.safe_load((PROFILES / 'e_static_sim.yaml').read_text())
    data['robot_spec'] = os.path.relpath(PROFILES.parent / 'robots/huananhu_omni.yaml', tmp_path)
    path = tmp_path / 'profile.yaml'
    path.write_text(yaml.safe_dump(data))
    omni = Profile(path)
    assert omni.robot_spec['holonomic'] and omni.speed == .2
    assert not hasattr(omni.plugin('controller', omni, None), 'target_height')
    data = profile.data
    data['robot_spec'] = str(default_spec())
    for bad in ({'x_min': 1.}, dict(profile.low_clearance_zones[0], target_height_m=.10),
                dict(profile.low_clearance_zones[0], x_max=math.nan)):
        data['low_clearance_zones'] = [bad]
        path.write_text(yaml.safe_dump(data))
        with pytest.raises(ValueError, match='low clearance zone'):
            Profile(path)


def test_alignment_feedforward_and_terminal_heading(profile):
    tracker = WheelLeggedTracker(profile, None)
    assert tracker.compute(pose(), straight(0., 1.), 0) == (0., 0., profile.yaw_speed)
    for i in range(30):
        vx, vy, w = tracker.compute(pose(yaw=math.pi/2), straight(0., .02, vy=.1),
                                     (i + 1) * 50_000_000)
        assert vy == 0. and abs(w) < 1e-8
    assert vx == pytest.approx(.1)
    tracker.reset_motion()
    assert tracker.compute(pose(), straight(0., 0., -.4), 20_000_000_000) == (0., 0., -.5)


def test_longitudinal_jerk_acceleration_reversal_and_pause(profile):
    tracker = WheelLeggedTracker(profile, None)
    velocities = [0.]
    for i, target in enumerate([straight(1., 0.)] * 35 + [straight(-1., 0.)] * 55
                               + [straight(0., 1.)] * 40):
        cmd = tracker.compute(pose(), target, i * 50_000_000)
        assert cmd[1] == 0.0 and abs(cmd[2]) <= profile.yaw_speed
        assert tracker.compute(pose(), target, i * 50_000_000) == cmd
        velocities.append(cmd[0])
    acceleration = np.diff(velocities) / .05
    assert max(velocities) == pytest.approx(.2)
    assert min(velocities) == pytest.approx(-.2)
    assert max(abs(acceleration)) <= profile.acceleration + 1e-10
    assert max(abs(np.diff(acceleration))) / .05 <= profile.robot_spec['max_jerk_m_s3'] + 1e-10


@pytest.mark.parametrize('sign,y', [(1, 4.46), (-1, -2.46)])
def test_pre_crouch_speed_and_recovery(profile, sign, y):
    tracker = WheelLeggedTracker(profile, None)
    target = straight(0., y)
    heights = []
    for i, x in enumerate([-4.01] * 30 + [-4.] * 32 + [-2.5] * 15 + [-1.45] + [-1.] * 40):
        cmd = tracker.compute(pose(sign*x, y), target, i * 50_000_000)
        heights.append(tracker.target_height)
        assert cmd[1] == 0.
        if i == 29:
            assert cmd[0] == pytest.approx(sign * profile.speed)
        if x in (-2.5, -1.45):
            assert tracker.target_height == pytest.approx(.20)
            assert cmd[0] == pytest.approx(sign * profile.speed * .45)
    assert heights[29] == .38 and heights[30] == pytest.approx(.38 - .25*.05)
    assert heights[-1] == .38 and cmd[0] == pytest.approx(sign * profile.speed)
    assert max(abs(np.diff(heights))) <= .25*.05 + 1e-10


@pytest.mark.parametrize('sign,y', [(1, 4.46), (-1, -2.46)])
def test_native_tunnel_before_expiry(profile, sign, y):
    if 'DS_ALGORITHM_TEST_LIBRARY' not in os.environ:
        pytest.skip('native library not supplied')
    library = Path(os.environ['DS_ALGORITHM_TEST_LIBRARY']).resolve()
    grid = profile.grid()
    state, goal = pose(-4.1 * sign, y), (-.9 * sign, y, 0.)
    assert grid.line_clear(state[:2], goal[:2])
    assert not grid.contains((-2.5 * sign, y - sign * .7))
    search, generator, tracker = (profile.plugin(role, profile, library)
                                  for role in ('search', 'trajectory', 'controller'))
    req = Request('test', 'goal', 1, 1, grid.version, state, goal, 0, time.monotonic() + .08)
    path = search.plan(req, grid)
    times, samples = generator.generate(path, req, grid)
    traj = Trajectory(req, 'tunnel', 0, 0, round((times[-1]+5)*1e9), times, samples)
    traj.validate()
    crossed = False
    for stamp in range(0, traj.expires_ns, 50_000_000):
        vx, vy, w = tracker.compute(state, traj, stamp)
        assert vy == 0. and abs(w) < 1e-7 and grid.contains(state[:2])
        if -3.5 <= sign * state.x <= -1.5:
            crossed = True
            assert tracker.target_height == pytest.approx(.20)
            assert abs(vx) <= profile.speed * .45 + 1e-9
        state = pose(state.x + vx * .05, y)
        if stamp >= times[-1]*1e9 and math.dist(state[:2], goal[:2]) <= .075:
            break
    assert crossed and math.dist(state[:2], goal[:2]) <= .075
    assert tracker.target_height == .38
    assert stamp + 500_000_000 < traj.expires_ns


def test_model_geometry_and_bridge_topics(profile):
    sdf = ET.parse(MODEL / 'models/wheel_legged_v1/model.sdf').find('model')
    urdf = ET.parse(MODEL / 'urdf/wheel_legged_v1.urdf').getroot()
    spec = profile.robot_spec
    for model in (sdf, urdf):
        assert model.get('name') == spec['name'] and not model.findall('.//mesh')
        assert model.find("link[@name='chassis']") is not None
        assert model.find("link[@name='lidar_mount']") is not None
        assert {'imu', 'gpu_lidar'} <= {el.get('type') for el in model.iter('sensor')}
        assert int(model.findtext('.//vertical/samples')) > 1
        for side in ('left', 'right'):
            leg = model.find(f"joint[@name='{side}_leg_joint']")
            assert leg.get('type') == 'prismatic'
            travel = leg.findtext('axis/limit/upper') if model is sdf else leg.find('limit').get('upper')
            assert float(travel) == pytest.approx(spec['stand_height_m'] - spec['crouch_height_m'])
            assert model.find(f"joint[@name='{side}_wheel_joint']").get('type') in ('continuous', 'revolute')
            wheel = model.find(f"link[@name='{side}_wheel']/collision/geometry/cylinder")
            assert float(wheel.findtext('radius') or wheel.get('radius')) == spec['wheel_radius_m']
    for link in sdf.findall('link'):
        names = [elem.get('name') for elem in link if elem.get('name')]
        assert len(names) == len(set(names))
    bridge = yaml.safe_load((MODEL / 'bridge.yaml').read_text())
    inputs = {entry['gz_topic_name'] for entry in bridge if entry['direction'] == 'ROS_TO_GZ'}
    assert inputs == {p.findtext('topic') for p in sdf.findall('plugin') if p.find('joint_name') is not None}
    assert inputs == {'/wheel_legged/' + name for name in (
        'left_wheel_velocity', 'right_wheel_velocity', 'left_leg_position', 'right_leg_position',
        'gimbal_yaw_position', 'gimbal_pitch_position')}


def test_adapter_differential_drive_interlock_and_stop(profile):
    drive = Drive(profile.robot_spec)
    names = ['left_leg_joint', 'right_leg_joint']
    drive.twist(.2, .5, .2, 0.)
    assert drive.step(0., .02) == ((0., 0.), None, None, False)
    drive.joints(names, [0., 0.], .01)
    drive.twist(.2, .5, .2, .01)
    (left, right), _, height, ready = drive.step(.01, .02)
    assert ready and height == .38
    assert (left + right) * .07 / 2 == pytest.approx(.3 * .02)
    assert (right - left) * .07 / .36 == pytest.approx(.8 * .02)
    drive.twist(0., .5, 0., .02)
    assert drive.step(.02, .02)[0] == (0., 0.)
    drive.height(.1)
    for i in range(1, 45):
        now = .02 * i
        drive.joints(names, [drive.compression] * 2, now)
        drive.twist(-.1, 0., 0., now)
        wheels, q, height, ready = drive.step(now, .02)
        assert ready and wheels[0] == wheels[1] < 0.
    assert q == pytest.approx(.18) and height == pytest.approx(.20)
    assert drive.step(now + .16, .02)[0] == (0., 0.)
    assert drive.step(now + .21, .02)[2:] == (None, False)
    drive.joints(names, [0., .18], now + .22)
    drive.twist(.1, 0., 0., now + .22)
    wheels, _, _, ready = drive.step(now + .22, .02)
    assert not ready and wheels == (0., 0.)


def test_executor_height_trace_only_records_transitions(profile):
    from executor import Navigation
    tracker = WheelLeggedTracker(profile, None)
    node = SimpleNamespace(controller=tracker, height_pub=Mock(), record=Mock(), height_phase=None)
    for i in range(30):
        tracker.compute(pose(-2.5, 4.46), straight(-1., 4.46), i*50_000_000)
        Navigation.publish_height(node)
    assert node.height_pub.publish.call_count == 30
    assert node.height_pub.publish.call_args.args[0].data == pytest.approx(.20)
    assert [call.kwargs['reference_settled'] for call in node.record.call_args_list] == [False, True]


def test_executor_rotates_guard_but_keeps_forward_body_command(profile):
    from executor import Navigation
    state = pose(-5., 0., math.pi/2)
    tracker = WheelLeggedTracker(profile, None)
    trajectory = straight(-5., 1.)
    stamp = 500_000_000
    line = Mock(return_value=True)
    task = SimpleNamespace(cancel_requested=False, deadline=math.inf, trajectory=trajectory,
                           target=(-5., 1., 0.), replacement_deadline=None, refresh_requested=False,
                           heading_correcting=False)
    node = SimpleNamespace(
        last_tick=None, clock_ns=stamp, task=task, profile=profile, controller=tracker,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=stamp)),
        live=None, update_live_map=Mock(), healthy=lambda _: True, state=lambda: (state, stamp),
        owns_graph=lambda: True, planner=SimpleNamespace(ready=True), was_ready=True,
        grid=SimpleNamespace(contains=lambda _: True), active_grid=SimpleNamespace(line_clear=line),
        publish=Mock(), finish=Mock(), height_pub=Mock(), publish_height=Mock())
    Navigation.control(node)
    vx, vy, _ = node.publish.call_args.args[0]
    assert vx > 0. and vy == 0.
    assert line.call_args.args[1] == pytest.approx((-5., .25 * vx))
    node.publish_height.assert_called_once()
    node.finish.assert_not_called()


def test_height_controller_cannot_run_on_the_omni_bridge():
    from executor import Navigation
    publishers = {'/sim/auto_cmd_vel': ['executor'], '/sim/actuator_cmd_vel': ['sim_command_gate'],
                  '/algorithm_sim/target_height': ['executor'], '/sim/posture_ready': ['legacy']}
    node = SimpleNamespace(
        height_pub=Mock(), live=None, get_name=lambda: 'executor',
        get_publishers_info_by_topic=lambda topic: [
            SimpleNamespace(node_name=name) for name in publishers.get(topic, [])])
    assert not Navigation.owns_graph(node)
    publishers['/sim/leg_height'] = ['legs']
    assert not Navigation.owns_graph(node)
    publishers['/sim/posture_ready'] = ['legs']
    assert Navigation.owns_graph(node)
    publishers['/algorithm_sim/target_height'].append('other')
    assert not Navigation.owns_graph(node)
    node.height_pub = None
    assert Navigation.owns_graph(node)


def test_stalled_slide_and_nonfinite_command_stop_wheels(profile):
    drive = Drive(profile.robot_spec)
    names = ['left_leg_joint', 'right_leg_joint']
    drive.height(.20)
    for i in range(30):
        now = i * .02
        drive.joints(names, [0., 0.], now)
        drive.twist(.1, 0., 0., now)
        wheels, q, _, ready = drive.step(now, .02)
    assert not ready and wheels == (0., 0.)
    drive.joints(names, [q, q], now)
    drive.twist(.1, math.nan, .1, now)
    assert drive.step(now, .02)[0] == (0., 0.)

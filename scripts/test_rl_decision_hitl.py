"""Contract, mixed demonstrations, headless self-play and live Fortress regression."""
from dataclasses import replace
import hashlib
from itertools import groupby
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rmul_rl_env import RmulRlEnv
from rmul_tactics import ROOT, SPAWNS, policy_context
from rl_decision_interface import (DECISION_SCHEMA, OBSERVATION_SCHEMA, OBS_DIM, OUTPUT_DIM,
                                   RuleBasedTacticalPolicy, ScriptedOrOnnxRlPolicy,
                                   TacticalDecision, TacticalObservation)
from sim_hitl_teleop_recorder import EpisodeRecorder, HumanCommand, Keyboard, ScriptedDemo
from sim_rm_referee import CAPTURE, ROBOTS, aim_at


BLUE, RED = ROBOTS
DEMO = [dict(time_s=5., mode='manual', cmd_vel=[-.1, 0, 0], aim_yaw_rad=.42,
             aim_pitch_rad=.05, target_height_m=.35),
        dict(time_s=6., mode='manual', cmd_vel=[.1, 0, 0], aim_yaw_rad=.42, target_height_m=.38),
        dict(time_s=7., mode='auto')]


def test_observation_roundtrip_and_mlp(tmp_path):
    obs = TacticalObservation((1., -1., 0.), (.1, -.1, .2), .38, 400, 20, 91,
                              (0., 0., 0.), True, (1., 2.), 'rl_policy', 'F', 1.)
    net = ScriptedOrOnnxRlPolicy()
    assert len(net.layers) == 2
    for profile in 'ABCDEF':
        for view in (obs, replace(obs, opponent_pose=None, line_of_sight_clear=False)):
            view = replace(view, active_profile=profile)
            assert TacticalObservation.from_vector(view.to_vector()) == view
            assert TacticalObservation(**json.loads(json.dumps(view.to_dict()))) == view
            assert set(view.to_dict()) == set(OBSERVATION_SCHEMA['required'])
    decision = net.act(obs)
    assert decision.intent == 'engage' and decision.fire
    assert set(decision.to_dict()) == set(DECISION_SCHEMA['required'])
    assert not net.act(obs).fire
    net.reset()
    assert net.act(obs) == decision
    assert net.act(replace(obs, hp=50)).intent == 'retreat_heal'
    path = tmp_path / 'mlp.json'
    net.export_json(path)
    assert ScriptedOrOnnxRlPolicy(path).act(obs) == decision
    path.write_text(json.dumps(dict(weights=np.zeros((OUTPUT_DIM, OBS_DIM)).tolist(),
                                    bias=[0, 0, 0, 0, 0, 5, -1, 0, 0])))
    assert ScriptedOrOnnxRlPolicy(path).act(obs).intent == 'hold'
    path.write_text('{"weights":[[1]],"bias":[0]}')
    with pytest.raises(ValueError):
        ScriptedOrOnnxRlPolicy(path)
    with pytest.raises(ValueError):
        replace(obs, line_of_sight_clear=False)
    for index, value in [(0, math.nan), (13, .5), (16, -1), (17, 6)]:
        vector = obs.to_vector()
        vector[index] = value
        with pytest.raises(ValueError):
            TacticalObservation.from_vector(vector)


def test_rule_hysteresis_and_interlocks():
    policy = RuleBasedTacticalPolicy(**policy_context(BLUE))
    obs = TacticalObservation(SPAWNS[BLUE], (0., 0., 0.), .38, 400., 0., 100,
                              SPAWNS[RED], True, (0., 0.), 'ai_bt', 'F', 0.)
    assert policy.act(obs).intent == 'flank'
    policy.arrived = True
    assert policy.act(obs).intent == 'engage'
    for hp in (100, 299):
        assert policy.act(replace(obs, hp=hp)).intent == 'retreat_heal'
    assert policy.act(replace(obs, hp=300)).intent == 'engage'
    for kwargs in [dict(heat=91), dict(ammo=0), dict(opponent_pose=None, line_of_sight_clear=False)]:
        assert not policy.act(replace(obs, match_time_s=3., **kwargs)).fire
    policy.opponent_alive = False
    assert policy.act(obs).intent == 'patrol'


def test_keyboard_deadman_and_handoff(monkeypatch):
    keys = iter([b'mwjic ', b'p'])
    keyboard = Keyboard()
    keyboard.fd, keyboard.current, keyboard.deadline = 0, HumanCommand(), 0.
    monkeypatch.setattr('select.select', lambda *args: ([0], [], []))
    monkeypatch.setattr(os, 'read', lambda *_: next(keys))
    cmd = keyboard(0.)
    assert cmd.mode == 'manual' and cmd.cmd_vel[0] > 0 and cmd.fire
    assert cmd.aim_yaw_rad > 0 and cmd.aim_pitch_rad > 0 and cmd.target_height_m == .2
    keyboard.deadline = 0.
    with monkeypatch.context() as patch:
        patch.setattr('select.select', lambda *args: ([], [], []))
        stopped = keyboard(.3)
        assert not stopped.fire and stopped.cmd_vel == (0., 0., 0.)
    assert keyboard(.4).mode == 'auto'


def read_dataset(directory):
    rows = [json.loads(line) for line in (directory / 'episodes.jsonl').read_text().splitlines()]
    fields = {'t_sim', 'robot_ns', 'obs_vector', 'obs_dict', 'action_cmd_vel', 'action_decision',
              'control_source', 'reward', 'done'}
    with np.load(directory / 'transitions.npz', allow_pickle=False) as data:
        assert set(data.files) == fields == set(rows[0])
        assert data['obs_vector'].shape == (len(rows), OBS_DIM)
        assert data['action_cmd_vel'].shape == (len(rows), 3)
        assert data['done'].dtype == np.bool_
        for key in fields:
            values = data[key].tolist()
            if key in ('obs_dict', 'action_decision'):
                values = list(map(json.loads, values))
            assert values == [r[key] for r in rows]
    for row in rows:
        obs = TacticalObservation(**row['obs_dict'])
        assert obs == TacticalObservation.from_vector(row['obs_vector'])
        assert obs.control_source == row['control_source']
        assert math.isfinite(row['reward'])
        TacticalDecision(**row['action_decision'])
    for name in {r['robot_ns'] for r in rows}:
        steps = [r for r in rows if r['robot_ns'] == name]
        assert np.allclose(np.diff([r['t_sim'] for r in steps]), .05)
        assert [r['done'] for r in steps] == [False]*(len(steps)-1) + [True]
    return rows


def test_bt_manual_bt_dataset(tmp_path):
    env = RmulRlEnv()
    policy = RuleBasedTacticalPolicy(**policy_context(RED))
    demo = ScriptedDemo([dict(time_s=.05, mode='manual', cmd_vel=[.1, 0., 0.], fire=True),
                         dict(time_s=.15, mode='auto')])
    recorder = EpisodeRecorder(tmp_path)
    for i in range(5):
        cmd = demo(env.match.time)
        manual = cmd.mode == 'manual'
        obs = replace(env.observations[RED], control_source='human_teleop' if manual else 'ai_bt')
        decision = cmd.decision(obs.self_pose) if manual else policy.act(obs)
        robot = env.match.robots[RED]
        recorder.begin(RED, env.match.time, vars(robot), obs, decision, cmd.cmd_vel if manual else None)
        env.step({BLUE: TacticalDecision('hold', SPAWNS[BLUE]), RED: decision})
        recorder.advance(dict(time=env.match.time, robots={RED: vars(robot)}), env.vel, done=i == 4)
    assert recorder.close() == 5
    rows = read_dataset(tmp_path)
    assert [r['control_source'] for r in rows] == ['ai_bt', 'human_teleop', 'human_teleop', 'ai_bt', 'ai_bt']
    assert rows[1]['action_cmd_vel'] == [.1, 0., 0.] and rows[1]['action_decision']['fire']
    with pytest.raises(FileExistsError):
        EpisodeRecorder(tmp_path)


def test_referee_occlusion_heat_hp_zone_and_tunnel():
    env = RmulRlEnv()
    blue, red = env.match.robots.values()
    assert all(obs.opponent_pose is None for obs in env.observations.values())
    actions = {name: TacticalDecision('hold', SPAWNS[name]) for name in ROBOTS}
    actions[BLUE] = replace(actions[BLUE], aim_yaw_rad=aim_at(blue.pose, red.pose)[0], fire=True)
    assert env.step(actions)[4][BLUE]['event']['result'] == 'blocked'
    assert (blue.ammo, blue.heat, red.hp) == (99, 10, 400)
    blue.pose, red.pose = (-5., 0., 0.), (-4., 0., math.pi)
    actions[BLUE] = replace(actions[BLUE], aim_yaw_rad=0.)
    _, rewards, _, _, infos = env.step(actions)
    assert infos[BLUE]['event']['result'] == 'hit' and red.hp == 375 and rewards[BLUE] > 1.
    blue.heat = 100
    assert env.step(actions)[4][BLUE]['event']['result'] == 'hot'
    assert blue.ammo == 98 and blue.heat == pytest.approx(99.4)
    blue.pose = (*CAPTURE, 0.)
    assert env.step(actions)[1][BLUE] > env.dt and blue.zone_score == env.dt
    blue.pose, env.height[BLUE] = (-3., 4.46, 0.), .20
    actions[BLUE] = TacticalDecision('tunnel_cross', (-1., 4.46, 0.), target_height_m=.20)
    assert env.step(actions)[1][BLUE] > .01*env.dt and blue.pose[0] > -3.
    with pytest.raises(ValueError):
        env.step(dict(actions, blue_1=replace(actions[BLUE], requested_profile='A')))


def test_headless_throughput_and_updated_export(tmp_path):
    count = 2000
    env = RmulRlEnv(max_steps=count)
    policies = {n: ScriptedOrOnnxRlPolicy(**policy_context(n)) for n in ROBOTS}
    start = time.perf_counter()
    for _ in range(count):
        result = env.step({n: policies[n].act(env.observations[n]) for n in ROBOTS})
    rate = count / (time.perf_counter()-start)
    print(f'1v1 including both policies: {rate:.1f} steps/s')
    assert rate >= 500 and all(result[3].values()) and not any(result[2].values())
    assert not env.agents and all(robot.damage > 0 for robot in env.match.robots.values())
    assert set(env.reset(seed=4)[0]) == set(ROBOTS)
    net = policies[BLUE]
    net.layers[-1][1][5] += 10.
    path = tmp_path / 'updated.json'
    env.export_policy(path, net)
    assert ScriptedOrOnnxRlPolicy(path).act(env.observations[BLUE]).intent == 'hold'


def test_gazebo_rl_human_rl_duel(tmp_path):
    """Use DS_RL_SMOKE_OUTPUT only for a fresh persistent evidence directory."""
    output = Path(os.environ.get('DS_RL_SMOKE_OUTPUT', tmp_path / 'arena')).resolve()
    inputs = output.with_name(output.name + '_inputs')
    inputs.mkdir(parents=True, exist_ok=False)
    weights, script = inputs / 'policy.json', inputs / 'demo.json'
    env = RmulRlEnv()
    policy = ScriptedOrOnnxRlPolicy(**policy_context(BLUE))
    policy.layers[-1][1][8] = .025  # identifiable exported pitch, distinct from the fallback
    env.export_policy(weights, policy)
    script.write_text(json.dumps(DEMO))
    cmd = [sys.executable, '-B', str(ROOT / 'scripts/sim_rm_arena_duel.py'),
           '--blue-policy', 'rl', '--blue-policy-path', str(weights), '--red-policy', 'bt',
           '--teleop-robot', '/blue_1', '--teleop-script', str(script),
           '--output', str(output), '--record-dataset', str(output / 'dataset')]
    if os.environ.get('DS_ALGORITHM_TEST_LIBRARY'):
        cmd.extend(['--library', os.environ['DS_ALGORITHM_TEST_LIBRARY']])
    completed = subprocess.run(cmd, cwd=ROOT, timeout=135, capture_output=True, text=True)
    assert completed.returncode == 0, completed.stdout + completed.stderr
    report = json.loads((output / 'match_report.json').read_text())
    assert report['result'] == 'PASS' and all(report['checks'].values())
    assert report['policies'] == {BLUE: 'rl', RED: 'bt'}
    assert all(report['groups_exited'].values()) and not any(report['exit_codes'].values())
    assert report['sha256'][str(weights)] == hashlib.sha256(weights.read_bytes()).hexdigest()
    rows = read_dataset(output / 'dataset')
    assert len(rows) == report['transitions']
    blue, red = ([row for row in rows if row['robot_ns'] == '/' + n] for n in ROBOTS)
    assert len(blue) >= 520 and [r['t_sim'] for r in blue] == [r['t_sim'] for r in red]
    assert {r['control_source'] for r in red} == {'ai_bt'}
    assert [s for s, _ in groupby(r['control_source'] for r in blue)] == [
        'rl_policy', 'human_teleop', 'rl_policy']
    manual = [r for r in blue if r['control_source'] == 'human_teleop']
    assert len(manual) >= 35 and min(r['obs_dict']['self_height'] for r in manual) < .36
    assert min(r['obs_dict']['self_vel'][0] for r in manual) < -.05
    assert max(r['obs_dict']['self_vel'][0] for r in manual) > .05
    assert all(r['action_decision']['aim_pitch_rad'] == .025 for r in blue
               if 8. < r['obs_dict']['match_time_s'] < 10.)
    assert any(r['action_cmd_vel'][0] > .1 for r in blue if r['obs_dict']['match_time_s'] > 8.)
    goals = [r for r in report['goals'] if r['robot'] == BLUE and 'status' in r]
    assert [r['status'] for r in goals[:4]] == ['ACCEPTED', 'CANCELED', 'ACCEPTED', 'SUCCEEDED']
    assert goals[1]['reason'] == 'human_takeover' and goals[2]['goal_id'] != goals[1]['goal_id']
    assert any(row['commands'].get(BLUE, [0])[0] < -.05 and row['gate'][BLUE] == 'active'
               for row in report['telemetry'] if 5.3 < row['time'] - report['started'] < 6.)


def test_optional_onnx_linear_inference(tmp_path):
    onnx = pytest.importorskip('onnx')
    pytest.importorskip('onnxruntime')
    helper = onnx.helper
    weights = np.zeros((OBS_DIM, OUTPUT_DIM), dtype=np.float32)
    weights[7, 4] = .5
    graph = helper.make_graph(
        [helper.make_node('MatMul', ['observation', 'weights'], ['decision'])], 'linear',
        [helper.make_tensor_value_info('observation', onnx.TensorProto.FLOAT, [1, OBS_DIM])],
        [helper.make_tensor_value_info('decision', onnx.TensorProto.FLOAT, [1, OUTPUT_DIM])],
        [onnx.numpy_helper.from_array(weights, name='weights')])
    path = tmp_path / 'linear.onnx'
    onnx.save(helper.make_model(graph, ir_version=8, opset_imports=[helper.make_opsetid('', 13)]), path)
    policy = ScriptedOrOnnxRlPolicy(path, **policy_context(BLUE))
    obs = RmulRlEnv().observations[BLUE]
    assert policy.logits(obs)[4] == obs.hp / 2
    assert policy.act(obs).intent == 'tunnel_cross'

"""Training-only checks. Inference and the existing simulator do not require torch."""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

torch = pytest.importorskip('torch')
sys.path.insert(0, str(Path(__file__).resolve().parent))
import rmul_ppo as ppo


def test_gae_stops_at_each_scoreboard():
    rewards = np.array([[0., 1.], [0., -2.]])
    values = np.array([[.1, .2], [.3, -.4]])
    gae = ppo.advantages(rewards, values)
    terminal = rewards[:, 1] - values[:, 1]
    np.testing.assert_allclose(gae[:, 1], terminal)
    np.testing.assert_allclose(gae[:, 0], ppo.GAMMA * (values[:, 1] + ppo.LAMBDA * terminal)
                               - values[:, 0])


def test_export_matches_actor_and_preserves_fire_gate(tmp_path):
    env = ppo.RmulRlEnv()
    actor = ppo.network(len(ppo.INTENTS))
    path = tmp_path / 'policy.json'
    for side in ppo.ROBOTS:
        env.export_policy(path, ppo.portable(actor, side))
        model = ppo.ScriptedOrOnnxRlPolicy(path, **ppo.policy_context(side))
        obs = env.observations[side]
        logits = actor(torch.from_numpy(obs.to_vector() / ppo.SCALE)).detach().numpy()
        np.testing.assert_allclose(model.logits(obs), np.r_[logits, 1., 0., 0.], atol=1e-12)
        assert not obs.line_of_sight_clear and not model.act(obs).fire


def test_seeded_training_updates_and_refuses_overwrite(tmp_path):
    with pytest.raises(ValueError):
        ppo.train(tmp_path / 'odd', 42, 1, 3, 10)
    for name in ('one', 'two'):
        folder = tmp_path / name
        ppo.train(folder, 42, 2, 2, 64)
        rows = list(map(json.loads, (folder / 'training.jsonl').read_text().splitlines()))
        assert [sum(row['intent_counts']) for row in rows] == [128, 128]
        assert (folder / 'actor_000.json').read_bytes() != (folder / 'policy.json').read_bytes()
        with pytest.raises(FileExistsError):
            ppo.train(folder, 42, 2, 2, 64)
    assert (tmp_path / 'one/policy.json').read_bytes() == (tmp_path / 'two/policy.json').read_bytes()


def test_progress_is_bounded_and_separate_from_referee_score():
    env = ppo.RmulRlEnv(260)
    actor = ppo.network(len(ppo.INTENTS))
    blue, red = ppo.ROBOTS

    def collect(weight):
        return ppo.rollout(env, (blue, ppo.portable(actor, blue)), (red, ppo.portable(actor, red)),
                           np.random.default_rng(7), weight)

    _, actions, base, margin = collect(0.)
    _, repeated, shaped, actual = collect(4.)
    assert actions == repeated and margin == actual
    assert sum(base) * 25 == pytest.approx(margin)
    assert 0 < sum(shaped) - sum(base) <= 4 * 2.25 + 1e-10
    assert np.all(np.asarray(shaped) >= base)


def test_team_actor_matches_deployment(tmp_path):
    from rmul_team_env import ACTIONS, FEATURES, PERIOD, TeamEnv, TeamPolicy
    from sim_rmul_3v3 import Arena
    actor = ppo.network(len(ACTIONS), len(FEATURES))
    path = tmp_path / 'team.json'
    TeamPolicy([p.detach().numpy() for p in actor.parameters()]).save(path)
    policy = TeamPolicy.load(path)
    arena = Arena(seed=13, race=True, teams={'red': path, 'blue': path})
    env = TeamEnv('ideal')
    x, mask = env.reset(13)
    for _ in range(40):
        actions = policy.select(x, mask)
        logits = actor(torch.from_numpy(x)).detach().numpy()
        np.testing.assert_array_equal(actions, np.where(mask, logits, -np.inf).argmax(1))
        (x, mask), rewards, done = env.step(actions)
        assert not done and rewards.sum() == pytest.approx(0.)
        for _ in range(PERIOD):
            arena.step()
        assert arena.frame() == env.arena.frame()
    data = json.loads(path.read_text())
    data['features'].reverse()
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        TeamPolicy.load(path)


def test_team_update_mixed_lengths_and_forced_actions():
    from rmul_team_env import ACTIONS, FEATURES
    actor = ppo.network(len(ACTIONS), len(FEATURES))
    critic = ppo.network(1, len(FEATURES))
    optimizer = torch.optim.Adam([*actor.parameters(), *critic.parameters()], lr=.001)
    initial = actor[0].weight.detach().clone()
    rng = np.random.default_rng(12)
    matches = []
    for n in (2, 5):
        obs = rng.normal(size=(n, 3, len(FEATURES)))
        mask = np.ones((n, 3, len(ACTIONS)), dtype=bool)
        mask[:, 0, 1:] = False
        matches.append(((obs, mask, mask.argmax(2), rng.normal(size=(n, 3))), {}))
    stats = ppo.team_update(actor, critic, optimizer, matches)
    assert stats['free_choices'] == sum(stats['free_counts']) == 14
    assert np.isfinite(stats['sampled_kl']) and not torch.equal(initial, actor[0].weight)


def test_v2_mixed_rollout_matches_deployment_and_seat_override(tmp_path):
    from rmul_team_env import FEATURES_V2, PERIOD, TeamEnv, TeamPolicy, inputs
    from sim_rmul_3v3 import Arena
    def make_actor(path, width, prefer):
        p = TeamPolicy([np.zeros((1,width)),np.zeros(1),np.zeros((4,1)),np.eye(4)[prefer]])
        p.save(path)
        return TeamPolicy.load(path)
    path=tmp_path/'team.json'
    actor=make_actor(path,len(FEATURES_V2),0)
    env=TeamEnv('mixed')
    x,m=env.reset(42)
    a=Arena(seed=42,race=True,teams=dict(red=path,blue=path),realism='mixed')
    for _ in range(22):
        (x,m),_,_=env.step(actor.select(x,m))
        for _ in range(PERIOD):
            a.step()
        assert a.frame()==env.arena.frame()
        np.testing.assert_array_equal(x[:3],inputs(a,'red')[0])
    a.robots['red_3']=make_actor(tmp_path/'seat.json',37,2)
    a.index['red_3']=1
    a.returning.clear()
    a.game.units['red_3'].weak=False
    a.game.units['red_3'].hp=350
    a.game.units['red_3'].ammo=100
    a.step()
    assert a.orders['red_3']=='hold' and a.sources['red_3']=='robot_ppo'
    assert a.sources['red_1']=='ppo' and a.sources['red_7']=='ppo'


@pytest.mark.parametrize('width,version', [(37,'rmul-3v3-v1'),(45,'rmul-3v3-v2')])
def test_dual_sentry_rejects_previous_roster(tmp_path, width, version):
    from rmul_team_env import TeamPolicy
    path = tmp_path/'old.json'
    policy = TeamPolicy([np.zeros((1,width)),np.zeros(1),np.zeros((4,1)),np.zeros(4)])
    policy.save(path)
    data = json.loads(path.read_text())
    assert data['features'][:3] == ['omni_sentry', 'infantry', 'wheel_sentry']
    data['version'] = version
    data['features'][:3] = ['heavy', 'infantry', 'sentry']
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='dual-sentry'):
        TeamPolicy.load(path)


def test_sentry_tree_priorities_and_masks():
    from rmul.sentry_bt import SentryTree
    from rmul.team_policy import FEATURES, ACTIONS
    x = np.zeros((3, len(FEATURES)))
    x[:, :3] = np.eye(3)
    for key in ('hp', 'remaining', 'near_here', 'hp7'):
        x[:, FEATURES.index(key)] = 1
    mask = np.ones((3, len(ACTIONS)), dtype=bool)
    for style, expected in [('press', ['flank', 'hold', 'engage']),
                            ('anchor', ['engage', 'hold', 'engage']),
                            ('relay', ['hold', 'flank', 'flank'])]:
        tree = SentryTree(style)
        assert [ACTIONS[i] for i in tree.select(x, mask)] == expected
        weak = x.copy()
        weak[:, FEATURES.index('hp')] = .2
        assert all(ACTIONS[i] == 'retreat_heal' for i in tree.select(weak, mask))
        assert all(ACTIONS[i] == 'hold' for i in tree.select(weak, mask & [0, 0, 1, 0]))


def test_sentry_roster_and_actor_roundtrip(tmp_path):
    from rmul.arena import Arena
    from rmul.team_policy import TeamPolicy, FEATURES
    arena = Arena(all_sentry=True, trees={'red': 'relay'}, match_speed=True)
    assert all(u.role == 7 and u.ammo == 750 for u in arena.game.units.values())
    assert Arena().game.units['red_3'].role == 3
    arena.step()
    assert arena.sources['red_3'] == 'bt'
    assert all(not u.wheel_legged and u.model == 'huananhu_demo' for u in arena.game.units.values())
    assert np.linalg.norm(arena.velocity['red_1'][:2]) <= 1.2
    assert np.linalg.norm(arena.actual_vel['red_1']) <= 1.5/20
    path = tmp_path/'actor.json'
    TeamPolicy([np.zeros((2, len(FEATURES))), np.zeros(2), np.zeros((4, 2)), np.zeros(4)],
               all_sentry=True).save(path)
    assert Arena(all_sentry=True, teams={'red': path}).teams['red'].all_sentry
    with pytest.raises(ValueError, match='roster'):
        Arena(teams={'red': path})

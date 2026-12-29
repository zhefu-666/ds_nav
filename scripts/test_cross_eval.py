"""Run with python3 -B -m scripts.test_cross_eval. No engine build required."""
from types import SimpleNamespace
import unittest

import numpy as np

from learning.cross_eval import project, summarize
from rmul.motor_limits import MotorLimits
from rmul.team_policy import FEATURES_V2


class TransferTests(unittest.TestCase):
    def test_mirror_and_disabled(self):
        def observation(team, sign):
            robots = [
                dict(
                    team=team,
                    slot=s,
                    hp=100,
                    max_hp=100,
                    x=14 - 10 * sign,
                    y=7.5 + sign,
                    heading=0 if sign == 1 else np.pi,
                    heat=0,
                    max_heat=40,
                    ammo=50,
                    alive=s != 7,
                )
                for s in (7, 1, 3)
            ]
            obs = dict(
                arena=dict(width=28, height=15),
                team=team,
                robots=robots,
                remaining=5,
                enemies=[dict(alive=True, x=14, y=7.5)],
            )
            return project(obs, 10, {team: {str(s): (0, 0) for s in (1, 3, 7)}})

        red, masks = observation('red', 1)
        blue, other = observation('blue', -1)
        self.assertEqual(red.shape, (3, len(FEATURES_V2)))
        np.testing.assert_allclose(red, blue, atol=1e-12)
        np.testing.assert_array_equal(masks, other)
        self.assertEqual(masks[2].tolist(), [False, False, True, False])
        self.assertEqual(red[2, 14], 0)

    def test_error_drops_both_sides(self):
        rows = [
            dict(backend='arena1', seed=1, side='red', winner='red'),
            dict(backend='arena1', seed=1, side='blue', error='failed'),
        ]
        stats = summarize(rows)['arena1']
        self.assertEqual((stats['pairs'], stats['wins'], stats['excluded_seeds']), (0, 0, [1]))

    def test_motor_envelope(self):
        m = SimpleNamespace(
            actuator=lambda name: SimpleNamespace(id=0),
            actuator_trnid=np.array([[0, 0]]),
            jnt_type=np.array([3]),
            actuator_trntype=np.array([0]),
            actuator_gear=np.array([[1]]),
            jnt_dofadr=np.array([0]),
            actuator_forcelimited=np.array([1]),
            actuator_forcerange=np.array([[-35.0, 35.0]]),
        )
        limits = MotorLimits(m, {'joint': (40, 20, 100, 0.8)})
        for speed, expected in [
            (0, (-35, 35)),
            (10, (-35, 8)),
            (-10, (-8, 35)),
            (19, (-35, 2)),
            (21, (-35, 0)),
            (-21, (0, 35)),
            (0, (-35, 35)),
        ]:
            limits.apply(m, SimpleNamespace(qvel=np.array([speed])))
            np.testing.assert_allclose(m.actuator_forcerange[0], expected)
        with self.assertRaises(ValueError):
            MotorLimits(m, {'joint': (40, 0, 100, 0.8)})


if __name__ == '__main__':
    unittest.main()

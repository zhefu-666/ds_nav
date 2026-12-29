"""Regression checks for map coordinates, trajectory validity and native timing."""
from dataclasses import replace
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/algorithm_framework/ds_navigation_executor'))

from contracts import Request, State, Trajectory, body_velocity
from grid import AStar, Grid
from plugins import Profile


def request(grid, goal=(-4.4, -.55, -.3), state=State(-5., 0., 0., 0., 0., 0.)):
    return Request('test', 'goal', 2, 1, grid.version, state, goal, 1, time.monotonic() + .08)


def test_static_grid_rejects_unknown_and_uses_bottom_left_origin(tmp_path):
    pixels = np.full((12, 12), 255, dtype=np.uint8)
    pixels[2, 7] = 205
    pixels[8, 3] = 0
    Image.fromarray(pixels).save(tmp_path / 'map.pgm')
    path = tmp_path / 'map.yaml'
    path.write_text('image: map.pgm\norigin: [-2, -3, 0]\nresolution: 1\n'
                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    grid = Grid(path, 1, .1)
    unknown, occupied = grid.center((7, 9)), grid.center((3, 3))
    assert grid.index(unknown) == (7, 9)
    assert grid.index(occupied) == (3, 3)
    assert not grid.contains(unknown)
    assert not grid.contains(occupied)
    assert not grid.contains((-2.01, 0.))
    start, end = grid.center((3, 6)), grid.center((3, 1))
    assert not grid.line_clear(start, end)
    state = State(*start, 0., 0., 0., 0.)
    route = AStar().plan(request(grid, (*end, 0.), state), grid)
    assert len(route) > 2
    assert all(grid.line_clear(a, b) for a, b in zip(route, route[1:]))


def test_timed_reference_uses_interpolation_and_rejects_invalid_contracts():
    req = Request('test', 'task', 1, 1, 'map-version', State(0., 0., 0., 0., 0., 0.),
                  (1., 0., 0.), 1, 0.)
    samples = np.zeros((3, 8))
    samples[:, 0] = [0., .4, 1.]
    trajectory = Trajectory(req, 'trajectory', 1, 1, 2_000_000_001,
                            np.array([0., .4, 1.]), samples)
    trajectory.validate()
    np.testing.assert_allclose(trajectory.reference(200_000_001, np.array([.1, .8]))[:, 0],
                               [.3, 1.])
    for invalid in (
        replace(trajectory, times=np.array([0., .4, .4])),
        replace(trajectory, expires_ns=10),
        replace(trajectory, request=replace(req, frame='odom')),
        replace(trajectory, request=replace(req, measurement_ns=3)),
        replace(trajectory, samples=np.full_like(samples, np.nan)),
    ):
        with pytest.raises(ValueError):
            invalid.validate()


def test_body_transform_caps_norm_and_rejects_nonfinite():
    np.testing.assert_allclose(body_velocity((.5, 0., -.6), math.pi / 2, .3, .5),
                               (0., -.3, -.5), atol=1e-12)
    with pytest.raises(ValueError):
        body_velocity((float('inf'), 0., 0.), 0., .3, .5)


@pytest.mark.skipif('DS_ALGORITHM_TEST_LIBRARY' not in os.environ, reason='native adapter not supplied')
def test_native_minco_and_mpc():
    profile = Profile(ROOT / 'config/algorithm_framework/profiles/b_static_sim.yaml')
    grid = profile.grid()
    library = Path(os.environ['DS_ALGORITHM_TEST_LIBRARY']).resolve()
    search = profile.plugin('search')
    generator = profile.plugin('trajectory', profile, library)
    controller = profile.plugin('controller', profile, library)
    req = request(grid)
    route = search.plan(req, grid)
    times, samples = generator.generate(route, req, grid)
    trajectory = Trajectory(req, 'native', 1, 1, 1 + round((times[-1] + 5.)*1e9), times, samples)
    trajectory.validate()
    np.testing.assert_allclose(samples[-1, [0, 1, 6]], req.goal, atol=1e-10)
    np.testing.assert_allclose(samples[[0, -1], 2:6], np.zeros((2, 4)), atol=1e-10)
    assert np.linalg.norm(samples[:, 2:4], axis=1).max() <= profile.speed + 1e-10
    assert np.linalg.norm(samples[:, 4:6], axis=1).max() <= profile.acceleration + 1e-10
    vx, vy, omega = controller.compute(req.state, trajectory, 1_000_000_000)
    assert vx > 0 and vy < 0 and omega < 0


@pytest.mark.skipif('DS_ALGORITHM_TEST_LIBRARY' not in os.environ, reason='native adapter not supplied')
def test_stalled_worker_is_replaced_and_cannot_return_a_late_trajectory():
    import signal
    from types import SimpleNamespace

    from executor import IsolatedPlanner

    profile = Profile(ROOT / 'config/algorithm_framework/profiles/b_static_sim.yaml')
    grid = profile.grid()
    library = Path(os.environ['DS_ALGORITHM_TEST_LIBRARY']).resolve()
    planner = IsolatedPlanner(profile, library, grid.version)

    def wait_ready():
        deadline = time.monotonic() + 7.
        while time.monotonic() < deadline and not planner.ready:
            planner.poll(time.monotonic())
            time.sleep(.005)
        assert planner.ready

    try:
        wait_ready()
        previous = planner.process.pid
        os.kill(previous, signal.SIGSTOP)
        task = SimpleNamespace(identifier='old', target=(-4.4, 0., 0.))
        state = State(-5., 0., 0., 0., 0., 0.)
        submitted = planner.submit('test', task, 2, state, 1, time.monotonic())
        result = None
        while result is None and time.monotonic() - submitted.deadline < .5:
            result = planner.poll(time.monotonic())
            time.sleep(.005)
        assert result[0] == submitted and result[1] == 'TIMEOUT'
        assert planner.process.pid != previous
        wait_ready()
        later = planner.submit('test', task, 3, state, 1, time.monotonic())
        result = None
        while result is None and time.monotonic() < later.deadline:
            result = planner.poll(time.monotonic())
            time.sleep(.005)
        assert result[0] == later and result[1] == 'SUCCESS'
        assert result[0].epoch == 3
    finally:
        planner.close()


def test_live_map_retains_unknown_obstacle_and_clears_observed_free(tmp_path):
    from live_projection import Projection, fuse, trajectory_clear

    pixels = np.full((12, 12), 255, dtype=np.uint8)
    pixels[8, 3] = 0
    Image.fromarray(pixels).save(tmp_path / 'map.pgm')
    f = tmp_path / 'map.yaml'
    f.write_text('image: map.pgm\norigin: [0, 0, 0]\nresolution: 1\n'
                 'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    grid = Grid(f, 1, .1)
    definition = Projection(1, 1., 2, 2, .5, (7., 7.), (0., 0.), 0., bytes([0, 0, 0, 100]))
    current = fuse(grid, definition, .1)
    assert current.occupied_cells == 1 and not current.safe[7, 7]
    assert not trajectory_clear(grid, current.safe, np.array([[6.5, 6.5], [7.5, 7.5]]))
    unknown = fuse(grid, replace(definition, values=bytes([0, 0, 0, 255])), .1, current)
    assert unknown.revision == current.revision
    cleared = fuse(grid, replace(definition, values=bytes([255, 255, 255, 0])), .1, unknown)
    assert cleared.safe[7, 7]
    assert not cleared.safe[3, 3]
    rotated = fuse(grid, replace(definition, origin=(0., 0.), map_origin=(8., 7.),
                                 map_yaw=math.pi / 2), .1)
    assert rotated.occupied_cells == 1 and not rotated.safe[7, 7]


def test_live_map_expires_unknown_only_inside_observation_window():
    from types import SimpleNamespace

    from live_projection import Projection, fuse

    free = np.ones((1, 1), dtype=bool)
    grid = SimpleNamespace(width=1, height=1, cell=1., origin=(0., 0.), prior_free=free, safe=free)
    hit = Projection(1_000_000_000, 1., 2, 1, .5, (0., 0.), (0., 0.), 0., bytes([100, 100]))
    current = fuse(grid, hit, .1)
    unknown = replace(hit, stamp_ns=1_500_000_000, values=bytes([255, 255]))
    brief = fuse(grid, unknown, .1, current)
    assert brief.observed_occupied[0].all()

    # Only the right fine cell remains in view at the two-second boundary.
    shifted = replace(unknown, stamp_ns=3_000_000_000, origin=(.5, 0.))
    expired = fuse(grid, shifted, .1, brief)
    assert expired.observed_occupied[0].tolist() == [True, False]
    later = fuse(grid, replace(shifted, stamp_ns=3_500_000_000), .1, expired)
    assert later.occupied_cells == 1 and later.observed_occupied[0, 0]


@pytest.mark.skipif('DS_ALGORITHM_TEST_LIBRARY' not in os.environ, reason='native adapter not supplied')
def test_native_smac_same_cell_and_kastar_preserved_timing():
    from search_plugins import Kastar

    root = ROOT / 'config/algorithm_framework/profiles'
    library = Path(os.environ['DS_ALGORITHM_TEST_LIBRARY']).resolve()
    if not library.with_name('libds_algorithm_sim_search.so').exists():
        pytest.skip('matrix search adapter not supplied')
    a, c, d, e = (Profile(root / f'{name}_static_sim.yaml') for name in 'acde')
    grid = a.grid()
    smac = a.plugin('search', a, library)
    yaw = request(grid, (-5., 0., .3))
    assert smac.plan(yaw, grid) == [yaw.state[:2], yaw.goal[:2]]
    near_rest = State(-5.003525, -.019269, 0., -.00235, -.00255, 0.)
    req = request(grid, (-4.4, 0., 0.), near_rest)
    kastar = c.plugin('search', c, library)
    assert isinstance(kastar, Kastar)
    assert kastar.plan(req, grid)
    timed = d.plugin('direct', d, library)
    raw = timed.generate(request(grid, req.goal, near_rest), grid)
    times, points = timed.direct(request(grid, req.goal, near_rest), grid)
    np.testing.assert_allclose(times, raw[:, 0], atol=0)
    np.testing.assert_allclose(points[:, :6], raw[:, 1:], atol=0)
    assert d.pipeline == 'direct_trajectory'
    assert e.data['plugins']['controller'] == 'plugins:FeedforwardFeedback'


def test_active_sdf_overhang_and_cad_envelope_guard():
    from grid import field_obstacles

    profile = Profile(ROOT / 'config/algorithm_framework/profiles/b_static_sim.yaml')
    west, east = field_obstacles(*profile.scene)
    np.testing.assert_allclose(west, [[-3.5, 0.], [-1.5, 4.06]], atol=1e-8)
    np.testing.assert_allclose(east, [[1.5, -2.06], [3.5, 2.]], atol=1e-8)
    grid = profile.grid()
    assert not grid.contains((-3.4, -.58))
    assert grid.contains((-3.4, -1.))
    assert not grid.line_clear((-4.75, .55), (-3.4, -1.))
    req = request(grid, (-3.4, -1., -.15), State(-4.75, .55, 0., 0., 0., 0.))
    route = AStar().plan(req, grid)
    assert len(route) > 2
    assert all(grid.line_clear(a, b) for a, b in zip(route, route[1:]))
    reserve = grid.planning_reserve()
    assert not np.any(reserve.safe & ~grid.safe)
    assert reserve.safe.sum() < grid.safe.sum()
    buffered_route = AStar().plan(req, reserve)
    assert len(buffered_route) > 2
    assert all(grid.line_clear(a, b) for a, b in zip(buffered_route, buffered_route[1:]))


def test_failed_replacement_uses_only_the_first_deadline():
    from types import SimpleNamespace
    from unittest.mock import Mock, patch

    from executor import Navigation

    previous = SimpleNamespace(trajectory_id='old')
    task = SimpleNamespace(identifier='goal', replacement_deadline=None, trajectory=previous)
    node = SimpleNamespace(task=task, record=Mock(), finish=Mock(),
                           planner=SimpleNamespace(poll=lambda stamp: None))
    Navigation.replacement_failed(node, task, 'TIMEOUT', 7.)
    assert task.refresh_requested
    assert task.replacement_deadline == 7.2
    Navigation.replacement_failed(node, task, 'NO_PATH', 7.12)
    assert task.replacement_deadline == 7.2
    with patch('executor.time.monotonic', return_value=7.19):
        Navigation.planning_result(node)
    node.finish.assert_not_called()
    with patch('executor.time.monotonic', return_value=7.2):
        Navigation.planning_result(node)
    node.finish.assert_called_once_with('FAILED', 'replacement_grace_expired')


def test_replacement_service_requires_active_owned_trajectory():
    from types import SimpleNamespace

    from executor import Navigation

    task = SimpleNamespace(trajectory=object(), refresh_requested=False,
                           cancel_requested=False)
    node = SimpleNamespace(task=task, was_ready=True, planner=SimpleNamespace(pending=None))
    response = SimpleNamespace(success=False, message='')
    assert Navigation.request_replan(node, None, response).success is True
    assert task.refresh_requested
    response = SimpleNamespace(success=False, message='')
    assert Navigation.request_replan(node, None, response).success is False


@pytest.mark.parametrize('already_braking, xy_error, elapsed_ns, success', [
    (True, .01, 100_000_000, True),
    (False, .01, 100_000_000, False),
    (True, .10, 100_000_000, False),
    (True, .01, 1_000_000_001, False),
])
def test_expired_trajectory_can_only_confirm_existing_stop(already_braking, xy_error, elapsed_ns, success):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from executor import Navigation

    expires_ns = 2_000_000_000
    clock_ns = expires_ns + elapsed_ns
    state = State(xy_error, 0., 0., 0., 0., 0.)
    task = SimpleNamespace(cancel_requested=False, deadline=math.inf,
                           trajectory=SimpleNamespace(start_ns=1, times=np.array([1.]), expires_ns=expires_ns),
                           target=(0., 0., 0.), checked_revision=None, replacement_deadline=None,
                           heading_correcting=False, settled_at_ns=expires_ns - 500_000_000,
                           terminal_brake_ns=expires_ns - 550_000_000 if already_braking else 0)
    node = SimpleNamespace(
        last_tick=None, clock_ns=clock_ns,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=clock_ns)),
        live=None, update_live_map=Mock(), healthy=lambda _: True, state=lambda: (state, clock_ns),
        owns_graph=lambda: True, planner=SimpleNamespace(ready=True), was_ready=True,
        task=task, grid=SimpleNamespace(contains=lambda _: True), publish=Mock(), finish=Mock(),
        controller=Mock())

    Navigation.control(node)

    node.controller.compute.assert_not_called()
    if success:
        node.publish.assert_called_once_with()
        node.finish.assert_called_once_with('SUCCEEDED', 'goal_and_estimated_stop')
    else:
        node.publish.assert_not_called()
        node.finish.assert_called_once_with('FAILED', 'expired_trajectory')


def test_clock_rollback_stops_and_rejects_the_old_planner_result():
    from types import SimpleNamespace
    from unittest.mock import Mock
    from executor import Navigation

    reset_ns = 100_000_000
    old_request = Request('test', 'task', 7, 12, 'old-map', State(0., 0., 0., 0., 0., 0.),
                          (1., 0., 0.), 2_000_000_000, time.monotonic() + .08)
    task = SimpleNamespace(identifier='task', cancel_service=object())
    node = SimpleNamespace(
        clock_ns=2_000_000_000, clock_at=time.monotonic(), last_tick=None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=reset_ns)),
        task=task, epoch=7, owned_auto=True, mode='auto', modes=Mock(), live=Mock(),
        grid=object(), active_grid=object(), map_revision='old-map', update_live_map=Mock(),
        was_ready=True, readiness=Mock(), record=Mock(), publish=Mock(),
        send_status=Mock(), destroy_service=Mock(),
        planner=SimpleNamespace(ready=True, poll=lambda _: (old_request, 'SUCCESS', time.monotonic(), None)))
    node.finish = lambda *args: Navigation.finish(node, *args)
    node.healthy = lambda now: now - node.clock_at <= .5

    Navigation.control(node)
    Navigation.planning_result(node)

    assert node.task is None and node.epoch == 8 and node.mode == 'disabled'
    assert node.active_grid is node.grid and node.map_revision is None
    node.live.reset.assert_called_once_with()
    node.publish.assert_called_once_with()
    node.send_status.assert_called_once_with('task', 'FAILED', 'clock_rollback')
    node.destroy_service.assert_called_once_with(task.cancel_service)
    node.record.assert_any_call('terminal', task='task', status='FAILED', reason='clock_rollback')
    node.record.assert_any_call('discarded', request=12, reason='stale_epoch')


@pytest.mark.parametrize('override, reason', [
    ({'frame_id': 'odom'}, 'invalid_frame'),
    ({'position': [math.nan, 0, 0]}, 'nonfinite_pose'),
    ({'orientation': [0, 0, math.inf, 1]}, 'nonfinite_pose'),
    ({'position': [0, 0, .011]}, 'invalid_planar_pose'),
    ({'orientation': [0, 0, 0, 0]}, 'invalid_planar_pose'),
    ({'behavior_tree': 'custom'}, 'unsupported_behavior_tree'),
    ({'position': [0, True, 0]}, 'invalid_pose'),
    ({}, 'not_ready'),
])
def test_task_rejection_is_immediate_and_does_not_preempt(override, reason):
    import json
    from types import SimpleNamespace
    from unittest.mock import Mock
    from executor import Navigation

    active = object()
    node = SimpleNamespace(accepted_ids={'active'}, task=active, epoch=1,
                           healthy=lambda _: False, send_status=Mock())
    node.validate_goal = lambda request: Navigation.validate_goal(node, request)
    request = dict(goal_id='next', frame_id='map', position=[0, 0, 0], orientation=[0, 0, 0, 1])
    request.update(override)
    Navigation.receive_goal(node, SimpleNamespace(data=json.dumps(request)))
    node.send_status.assert_called_once_with('next', 'REJECTED', reason)
    assert node.task is active and node.epoch == 1


def test_delayed_cancel_cannot_stop_a_replacement_goal():
    from types import SimpleNamespace
    from executor import Navigation
    from std_srvs.srv import Trigger

    task = SimpleNamespace(identifier='second', cancel_requested=False)
    node = SimpleNamespace(task=task)
    response = Navigation.cancel_goal(node, None, Trigger.Response(), 'first')
    assert not response.success and not task.cancel_requested
    response = Navigation.cancel_goal(node, None, Trigger.Response(), 'second')
    assert response.success and response.message == 'second' and task.cancel_requested


def test_projection_prediction_is_transient_and_opt_in():
    from types import SimpleNamespace
    from live_projection import Projection, fuse

    free = np.ones((32, 32), dtype=bool)
    grid = SimpleNamespace(width=32, height=32, cell=.05, prior_free=free,
                           safe=free, origin=(0., 0.))

    def frame(stamp, x):
        cells = np.zeros(free.shape, dtype=np.int8)
        if x is not None:
            cells[12:16, x] = 100
        return Projection(stamp, 0., 32, 32, .05, (0., 0.), (0., 0.), 0., cells.tobytes())

    initial = fuse(grid, frame(1_000_000_000, 10), .1, predictive=True)
    moved = frame(1_500_000_000, 12)
    baseline = fuse(grid, moved, .1, initial)
    result = fuse(grid, moved, .1, initial, predictive=True)
    assert result.predicted_cells > 0 and not baseline.predicted_cells
    assert baseline.safe[13, 18] and not result.safe[13, 18]
    assert np.array_equal(baseline.observed_occupied, result.observed_occupied)
    assert np.all(~result.safe | baseline.safe)
    assert fuse(grid, frame(1_600_000_000, None), .1, result, predictive=True).safe.all()
    for stamp, x in ((1_500_000_000, 10), (2_000_000_000, 12)):
        assert not fuse(grid, frame(stamp, x), .1, initial, predictive=True).predicted_cells

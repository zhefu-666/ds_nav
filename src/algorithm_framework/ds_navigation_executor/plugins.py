"""Profile loading, native MINCO/MPC adapters, and planning process endpoint."""
import ctypes
from dataclasses import replace
from importlib import import_module
import math
from pathlib import Path
import time

import numpy as np
import yaml

from contracts import angle_error
from grid import Grid


class Profile:
    def __init__(self, path):
        self.path = Path(path).resolve()
        self.data = yaml.safe_load(self.path.read_text())
        if self.data.get('schema_version') != 1:
            raise ValueError('unknown profile schema')
        roles = {
            'search_then_optimize': {'search', 'trajectory', 'controller'},
            'direct_trajectory': {'direct', 'controller'},
        }
        self.pipeline = self.data.get('pipeline', 'search_then_optimize')
        if self.pipeline not in roles or set(self.data['plugins']) != roles[self.pipeline]:
            raise ValueError('invalid planning pipeline plugin roles')
        sections = {
            'map': {'path', 'reduction', 'clearance_m', 'scene'},
            'limits': {'speed_m_s', 'yaw_rad_s', 'acceleration_m_s2'},
        }
        if (set(self.data) - {'schema_version', 'name', 'pipeline', 'plugins', *sections,
                             'robot_spec', 'low_clearance_zones'}
                or any(set(self.data[name]) != keys for name, keys in sections.items())):
            raise ValueError('unknown or missing profile field')
        self.map_path = (self.path.parent / self.data['map']['path']).resolve()
        self.grid_factor = self.data['map']['reduction']
        self.clearance = self.data['map']['clearance_m']
        scene = self.data['map']['scene']
        if set(scene) != {'world', 'model', 'blocked_collisions'} or not scene['blocked_collisions']:
            raise ValueError('invalid field clearance input')
        self.scene = ((self.path.parent / scene['world']).resolve(),
                      (self.path.parent / scene['model']).resolve(),
                      tuple(scene['blocked_collisions']))
        self.speed = float(self.data['limits']['speed_m_s'])
        self.yaw_speed = float(self.data['limits']['yaw_rad_s'])
        self.acceleration = float(self.data['limits']['acceleration_m_s2'])
        if not (0 < self.speed <= .3 and 0 < self.yaw_speed <= .5
                and 0 < self.acceleration <= .3):
            raise ValueError('profile exceeds simulation gate limits')
        self.robot_spec = None
        if 'robot_spec' in self.data:
            path = self.path.parent / self.data['robot_spec']
            spec = self.robot_spec = yaml.safe_load(path.read_text())
            if (spec.get('schema_version') != 1 or type(spec.get('holonomic')) is not bool
                    or not all(math.isfinite(spec[k]) and spec[k] > 0
                               for k in ('max_vx', 'max_omega', 'max_ax'))
                    or not math.isfinite(spec['max_vy'])
                    or not (spec['max_vy'] > 0 if spec['holonomic'] else spec['max_vy'] == 0)):
                raise ValueError('invalid robot capabilities')
            radius = spec['envelope']['radius_m']
            if not (max(math.hypot(x, y) for x, y in spec['footprint']) <= radius <= self.clearance):
                raise ValueError('map clearance must cover robot envelope')
            self.speed = min(self.speed, spec['max_vx'])
            if spec['holonomic']:
                self.speed = min(self.speed, spec['max_vy'])
            self.yaw_speed = min(self.yaw_speed, spec['max_omega'])
            self.acceleration = min(self.acceleration, spec['max_ax'])
        self.low_clearance_zones = self.data.get('low_clearance_zones', [])
        if not isinstance(self.low_clearance_zones, list):
            raise ValueError('expected a list of low clearance zones')
        for zone in self.low_clearance_zones:
            if (not isinstance(zone, dict)
                    or set(zone) != {'x_min', 'x_max', 'y_min', 'y_max', 'target_height_m'}
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in zone.values())
                    or zone['x_min'] >= zone['x_max'] or zone['y_min'] >= zone['y_max']
                    or not self.robot_spec or 'crouch_height_m' not in self.robot_spec
                    or not self.robot_spec['crouch_height_m'] <= zone['target_height_m']
                    < self.robot_spec['stand_height_m']):
                raise ValueError('invalid low clearance zone')

    def plugin(self, role, *args):
        name = self.data['plugins'][role]
        module, symbol = name.split(':')
        implementation = getattr(import_module(module), symbol)
        plugin = implementation(*args)
        if role == 'controller':
            if (self.robot_spec and not self.robot_spec['holonomic']
                    and not getattr(plugin, 'nonholonomic', False)):
                raise ValueError('controller does not enforce non-holonomic motion')
            if self.low_clearance_zones and not hasattr(plugin, 'target_height'):
                raise ValueError('controller does not support height scheduling')
        return plugin

    def grid(self):
        return Grid(self.map_path, self.grid_factor, self.clearance, self.scene)


class Native:
    def __init__(self, library):
        handle = ctypes.CDLL(str(library))
        pointer = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
        self.segment = handle.ds_minco_segment
        self.segment.argtypes = [pointer, pointer, ctypes.c_double, pointer]
        self.segment.restype = ctypes.c_int
        self.command = handle.ds_mpc_command
        self.command.argtypes = [pointer, pointer, ctypes.c_double, ctypes.c_double, pointer]
        self.command.restype = ctypes.c_int


class Minco:
    """Use existing MINCO S3NU with explicit segment times and rest knots."""

    def __init__(self, profile, library):
        self.profile = profile
        self.native = Native(library)

    def generate(self, path, request, grid):
        start_yaw = request.state.yaw
        goal_yaw = start_yaw + angle_error(request.goal[2], start_yaw)
        parts, times, elapsed = [], [], 0.
        for index, (a, b) in enumerate(zip(path, path[1:])):
            if time.monotonic() >= request.deadline:
                raise TimeoutError
            yaw_a = start_yaw if index == 0 else goal_yaw
            d = math.dist(a, b)
            speed = self.profile.speed
            if self.profile.low_clearance_zones:
                from wheel_legged import intersects
                spec = self.profile.robot_spec
                # Time the whole affected rest-to-rest segment at its lowest speed.
                if any(intersects(zone, *a, b[0] - a[0], b[1] - a[1],
                                  spec['pre_crouch_distance_m'])
                       for zone in self.profile.low_clearance_zones):
                    speed *= spec['crouch_speed_scale']
            duration = max(.25, 1.875 * d / speed,
                           math.sqrt(5.78 * d / self.profile.acceleration),
                           1.875 * abs(goal_yaw - yaw_a) / self.profile.yaw_speed)
            start, end = np.array([*a, yaw_a]), np.array([*b, goal_yaw])
            coefficients = np.empty((6, 3))
            if not self.native.segment(start, end, duration, coefficients):
                raise ValueError('MINCO segment solver failed')
            t = np.linspace(0., duration, math.ceil(duration / .05) + 1)[index > 0:]
            phase, rate, ramp = t, 1., 0.
            if self.profile.data['plugins']['controller'] == 'wheel_legged:WheelLeggedTracker':
                from wheel_legged import segment_clock
                t, phase, rate, ramp = segment_clock(duration, start, end, speed, self.profile, index)
            position = np.polynomial.polynomial.polyval(phase, coefficients).T
            derivative = np.polynomial.polynomial.polyder(coefficients, axis=0)
            velocity = np.polynomial.polynomial.polyval(phase, derivative).T
            second = np.polynomial.polynomial.polyder(derivative, axis=0)
            acceleration = np.polynomial.polynomial.polyval(phase, second).T
            if phase is not t:
                acceleration = acceleration * rate**2 + velocity * ramp
                velocity = velocity * rate
            # Restore the exact endpoint and derivative constraints of the
            # spline before occupancy checks at cell boundaries.
            position[-1], velocity[-1], acceleration[-1] = end, 0., 0.
            if not all(grid.contains(point) for point in position[:, :2]):
                raise ValueError('sampled trajectory leaves the inflated occupancy corridor')
            times.append(t + elapsed)
            parts.append(np.column_stack((position[:, :2], velocity[:, :2], acceleration[:, :2],
                                          position[:, 2], velocity[:, 2])))
            elapsed = times[-1][-1]
        return np.concatenate(times), np.concatenate(parts)


class Mpc:
    def __init__(self, profile, library):
        self.profile = profile
        self.native = Native(library)
        self.offsets = np.arange(1, 11) * .05

    def compute(self, state, trajectory, now_ns):
        reference = trajectory.reference(now_ns, self.offsets)
        # The trajectory yaw is continuous. Lift the measured yaw into that branch.
        yaw = reference[0, 2] - angle_error(reference[0, 2], state.yaw)
        state = np.array([state.x, state.y, yaw, state.vx, state.vy, state.omega])
        output = np.empty(3)
        if not self.native.command(state, np.ascontiguousarray(reference),
                                   self.profile.speed, self.profile.yaw_speed, output):
            raise ValueError('MPC solver failed')
        return output


class FeedforwardFeedback:
    """Omnidirectional map-frame velocity tracking with one shared time reference."""

    def __init__(self, _profile, _library):
        self.offset = np.array([.10])

    def compute(self, state, trajectory, now_ns):
        x, y, heading, vx, vy, yaw_rate = trajectory.reference(now_ns, self.offset)[0]
        return (vx + 1.5 * (x - state.x), vy + 1.5 * (y - state.y),
                yaw_rate + 1.8 * angle_error(heading, state.yaw))


def _inward_reference(request, snapshot):
    goal = request.goal[:2]
    x, y = snapshot.index(goal)
    unsafe = [snapshot.center((i, j))
              for j in range(y - 2, y + 3) for i in range(x - 2, x + 3)
              if not snapshot.traversable(i, j)]
    if not unsafe:
        return request

    # Distance to unsafe cell edges distinguishes points within the same 50 mm cell.
    half = snapshot.cell / 2

    def margin(point):
        return min(math.hypot(max(0., abs(point[0] - cx) - half),
                              max(0., abs(point[1] - cy) - half)) for cx, cy in unsafe)

    best, best_margin = None, margin(goal)
    for k in range(8):
        angle = k * math.pi / 4
        p = (goal[0] + .025 * math.cos(angle), goal[1] + .025 * math.sin(angle))
        clearance = margin(p)
        if (clearance > best_margin + 1e-12 and math.dist(goal, p) <= .030
                and snapshot.contains(p) and snapshot.line_clear(goal, p)):
            best, best_margin = p, clearance
    return request if best is None else replace(request, goal=(*best, request.goal[2]))


def plan_process(endpoint, profile_path, library, shared_mask=None):
    profile = Profile(profile_path)
    grid = profile.grid()
    direct = profile.pipeline == 'direct_trajectory'
    if direct:
        generator = profile.plugin('direct', profile, library)
    else:
        search = profile.plugin('search', profile, library)
        generator = profile.plugin('trajectory', profile, library)
    def generate(request, snapshot):
        if direct:
            return generator.direct(request, snapshot)
        route = search.plan(request, snapshot)
        return None if route is None else generator.generate(route, request, snapshot.motion_guard or snapshot)

    static_reserve = grid.planning_reserve()
    endpoint.send(('ready', grid.version))
    while True:
        try:
            request = endpoint.recv()
        except EOFError:
            return
        try:
            if request.map_version != grid.version:
                status, result = 'INVALID_INPUT', None
            else:
                snapshot = grid
                if request.map_revision is not None:
                    if shared_mask is None:
                        raise ValueError('missing occupancy buffer')
                    mask = np.frombuffer(shared_mask, dtype=np.uint8).astype(bool, copy=True)
                    snapshot = grid.with_mask(mask.reshape(grid.safe.shape))
                reserve = static_reserve if snapshot is grid else snapshot.planning_reserve()
                inside_reserve = reserve.contains(request.state[:2]) and reserve.contains(request.goal[:2])
                result = generate(request, reserve) if inside_reserve else None
                reserve_used = result is not None
                if result is None and time.monotonic() < request.deadline:
                    plan_request = request
                    if snapshot.contains(request.goal[:2]) and not reserve.contains(request.goal[:2]):
                        plan_request = _inward_reference(request, snapshot)
                    result = generate(plan_request, snapshot)
                if result is None:
                    status = 'NO_PATH'
                else:
                    status, result = 'SUCCESS', (*result, reserve_used)
        except TimeoutError:
            status, result = 'TIMEOUT', None
        except Exception as exc:
            status, result = 'INTERNAL_ERROR', str(exc)
        completed = time.monotonic()
        if completed > request.deadline:
            status, result = 'TIMEOUT', None
        endpoint.send((request, status, completed, result))

"""Adapters for the existing C++ SMAC and TDT kinodynamic A* implementations."""
import ctypes
from math import dist
from pathlib import Path
import time

import numpy as np

from contracts import angle_error


def checked_route(grid, interior, request):
    points = [request.state[:2], *(tuple(point) for point in interior), request.goal[:2]]
    result = [points[0]]
    current = 0
    while current < len(points) - 1:
        for future in range(len(points) - 1, current, -1):
            if time.monotonic() >= request.deadline:
                raise TimeoutError
            if grid.line_clear(points[current], points[future]):
                result.append(points[future])
                current = future
                break
        else:
            # The reserve guides the search. A native diagonal can graze
            # only that extra buffer at a corner. Keep its short segment
            # when the independent motion guard still permits the sweep.
            guard = grid.motion_guard
            if guard is None or not guard.line_clear(points[current], points[current + 1]):
                return None
            current += 1
            result.append(points[current])
    return result


class SearchLibrary:
    def __init__(self, library):
        handle = ctypes.CDLL(str(Path(library).with_name('libds_algorithm_sim_search.so')))
        mask = np.ctypeslib.ndpointer(dtype=np.uint8, ndim=2, flags='C_CONTIGUOUS')
        double = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
        common = [mask, ctypes.c_uint, ctypes.c_uint, double, double]
        self.smac = handle.ds_search_smac
        self.smac.argtypes = [*common, ctypes.c_double, ctypes.c_int, double]
        self.smac.restype = ctypes.c_int
        self.kastar = handle.ds_search_kastar
        self.kastar.argtypes = [*common, double, ctypes.c_int, double]
        self.kastar.restype = ctypes.c_int

    @staticmethod
    def inputs(request, grid):
        return (np.ascontiguousarray(grid.safe, dtype=np.uint8), grid.width, grid.height,
                np.array([*grid.origin, grid.cell]), np.array([*request.state[:2], *request.goal[:2],
                                                              *request.state[3:5]]))


class Smac:
    def __init__(self, _profile, library):
        self.native = SearchLibrary(library)

    def plan(self, request, grid):
        if grid.index(request.state[:2]) == grid.index(request.goal[:2]):
            # The upstream path type rejects fewer than two grid poses. Exact
            # in-cell translation and heading are still valid physical targets.
            return checked_route(grid, (), request)
        capacity = grid.width * grid.height
        output = np.empty((capacity, 2))
        inputs = self.native.inputs(request, grid)
        count = self.native.smac(*inputs, request.deadline - time.monotonic(), capacity, output)
        if count == -2:
            raise TimeoutError
        if count < 0:
            raise RuntimeError('SMAC adapter failed')
        if not count:
            return None
        return checked_route(grid, output[1:count-1], request)


class Kastar:
    def __init__(self, profile, library):
        self.native = SearchLibrary(library)
        self.limits = np.array([profile.speed, profile.acceleration])
        self.yaw_speed = profile.yaw_speed

    def generate(self, request, grid):
        capacity = 10000
        output = np.empty((capacity, 7))
        inputs = self.native.inputs(request, grid)
        # Below this stationary-noise band, TDT would otherwise spend its sole
        # initial expansion coasting within the same position/velocity cell.
        endpoints = inputs[-1]
        if np.linalg.norm(endpoints[4:6]) <= .025:
            endpoints[4:6] = 0.
        count = self.native.kastar(*inputs, self.limits, capacity, output)
        if time.monotonic() >= request.deadline:
            raise TimeoutError
        if count < 0:
            raise RuntimeError('Kastar adapter failed')
        if not count:
            return None
        raw = output[:count]
        if (not np.isfinite(raw).all() or raw[0, 0] != 0 or not np.all(np.diff(raw[:, 0]) > 0)
                or dist(raw[-1, 1:3], request.goal[:2]) > 1e-5
                or np.linalg.norm(raw[-1, 3:5]) > 1e-5
                or np.linalg.norm(raw[:, 3:5], axis=1).max() > self.limits[0] + 1e-8
                or np.linalg.norm(raw[:, 5:7], axis=1).max() > self.limits[1] + 1e-8):
            raise ValueError('invalid Kastar native trajectory')
        guard = grid.motion_guard or grid
        if not guard.contains(raw[0, 1:3]) or not all(
                guard.line_clear(a, b) for a, b in zip(raw[:-1, 1:3], raw[1:, 1:3])):
            return None
        return raw

    def plan(self, request, grid):
        result = self.generate(request, grid)
        if result is None:
            return None
        return checked_route(grid, result[1:-1, 1:3], request)


class KastarTimed(Kastar):
    def direct(self, request, grid):
        raw = self.generate(request, grid)
        if raw is None:
            return None
        yaw_change = angle_error(request.goal[2], request.state.yaw)
        native_duration = raw[-1, 0]
        duration = max(native_duration, .25, 1.875 * abs(yaw_change) / self.yaw_speed)
        # Preserve every native translation timestamp. Append stationary yaw samples when needed.
        if duration > native_duration:
            tail = np.linspace(native_duration, duration, int(np.ceil((duration-native_duration)/.05))+1)[1:]
            extension = np.zeros((len(tail), 7))
            extension[:, 0] = tail
            extension[:, 1:3] = raw[-1, 1:3]
            raw = np.vstack((raw, extension))
        phase = raw[:, 0] / duration
        yaw = request.state.yaw + yaw_change * phase**3 * (10. + phase * (-15. + 6. * phase))
        yaw_rate = yaw_change * 30. * phase**2 * (phase-1.)**2 / duration
        return raw[:, 0].copy(), np.column_stack((raw[:, 1:7], yaw, yaw_rate))

"""Convert independent ROGMap obstacle observations to the immutable planning grid."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import hashlib
import math

import numpy as np
from scipy.ndimage import distance_transform_edt


@dataclass(frozen=True)
class Projection:
    stamp_ns: int
    receipt_wall: float
    width: int
    height: int
    resolution: float
    origin: tuple[float, float]
    map_origin: tuple[float, float]
    map_yaw: float
    values: bytes


@dataclass(frozen=True)
class Overlay:
    stamp_ns: int
    receipt_wall: float
    revision: str
    safe: np.ndarray
    occupied_cells: int
    observed_occupied: np.ndarray
    last_occupied_ns: np.ndarray | None = None


def fuse(grid, observation, clearance, previous=None, unknown_clear_ns=2_000_000_000):
    values = np.frombuffer(observation.values, dtype=np.int8)
    if (observation.width <= 0 or observation.height <= 0
            or len(values) != observation.width * observation.height
            or not 0 < observation.resolution <= grid.cell
            or not all(math.isfinite(value) for value in (*observation.origin, *observation.map_origin,
                                                           observation.map_yaw))
            or not np.isin(values, (-1, 0, 50, 100)).all()):
        raise ValueError('invalid ROGMap occupancy snapshot')
    # Apply explicit free, passable and occupied observations immediately.
    matrix = values.reshape(observation.height, observation.width)
    rows, cols = np.nonzero(matrix >= 0)
    occupied = matrix[rows, cols] == 100
    x = observation.origin[0] + (cols + .5) * observation.resolution
    y = observation.origin[1] + (rows + .5) * observation.resolution
    cosine, sine = math.cos(observation.map_yaw), math.sin(observation.map_yaw)
    # Keep obstruction provenance at the observation resolution. Requiring
    # all fine cells of a coarse cell to be observed would keep an obstacle
    # after its own fine cells have been observed free.
    ratio = grid.cell / observation.resolution
    subdivision = round(ratio)
    if not math.isclose(ratio, subdivision, abs_tol=1e-5):
        raise ValueError('incompatible live and prior grid resolutions')
    cell = grid.cell / subdivision
    width, height = grid.width * subdivision, grid.height * subdivision
    mx = np.floor((observation.map_origin[0] + cosine*x - sine*y - grid.origin[0])/cell)
    my = np.floor((observation.map_origin[1] + sine*x + cosine*y - grid.origin[1])/cell)
    inside = (mx >= 0) & (mx < width) & (my >= 0) & (my < height)
    x, y = mx[inside].astype(np.intp), my[inside].astype(np.intp)
    occupied = occupied[inside]
    observed = np.zeros((height, width), dtype=bool)
    last_occupied_ns = np.zeros(observed.shape, dtype=np.int64)
    if previous is not None:
        if previous.observed_occupied.shape != observed.shape:
            raise ValueError('live map lattice changed within the same session')
        observed[:] = previous.observed_occupied
        if previous.last_occupied_ns is None:
            last_occupied_ns[observed] = previous.stamp_ns
        else:
            last_occupied_ns[:] = previous.last_occupied_ns
        observed[y[~occupied], x[~occupied]] = False
        # Map stale fine-cell centers back into the sliding window. Only an
        # in-window UNKNOWN can expire a hit; missing coverage retains it.
        sy, sx = np.nonzero(observed)
        stale = observation.stamp_ns - last_occupied_ns[sy, sx] >= unknown_clear_ns
        sy, sx = sy[stale], sx[stale]
        dx = grid.origin[0] + (sx + .5) * cell - observation.map_origin[0]
        dy = grid.origin[1] + (sy + .5) * cell - observation.map_origin[1]
        u = (cosine*dx + sine*dy - observation.origin[0]) / observation.resolution
        v = (-sine*dx + cosine*dy - observation.origin[1]) / observation.resolution
        visible = (u >= 0) & (u < observation.width) & (v >= 0) & (v < observation.height)
        unknown = matrix[v[visible].astype(np.intp), u[visible].astype(np.intp)] == -1
        observed[sy[visible][unknown], sx[visible][unknown]] = False
    observed[y[occupied], x[occupied]] = True
    last_occupied_ns[y[occupied], x[occupied]] = observation.stamp_ns
    blocked = observed.reshape(grid.height, subdivision, grid.width, subdivision).any(axis=(1, 3))
    # Prior obstacles have already been inflated. Do not enlarge a prior
    # obstacle just because a matching obstacle was observed in the same cell.
    blocked &= grid.prior_free
    if blocked.any():
        distance = distance_transform_edt(~blocked) * grid.cell
        safe = grid.safe & (distance >= clearance + math.sqrt(2.) * grid.cell)
    else:
        safe = grid.safe
    safe.setflags(write=False)
    observed.setflags(write=False)
    last_occupied_ns.setflags(write=False)
    revision = hashlib.sha256(safe.tobytes()).hexdigest()
    return Overlay(observation.stamp_ns, observation.receipt_wall, revision, safe,
                   int(np.count_nonzero(blocked)), observed, last_occupied_ns)


class LiveProjection:
    """One preprocessing thread, one pending observation, no control-thread grid conversions."""

    def __init__(self, grid, clearance):
        self.grid, self.clearance = grid, clearance
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='rog_projection')
        self.future = None
        self.pending = None
        self.latest = None
        self.last_stamp_ns = 0

    def feed(self, observation):
        if observation.stamp_ns <= self.last_stamp_ns:
            return
        self.last_stamp_ns = observation.stamp_ns
        self.pending = observation

    def poll(self):
        if self.future is not None and self.future.done():
            finished, self.future = self.future, None
            try:
                self.latest = finished.result()
            except ValueError:
                self.latest = None
        if self.future is None and self.pending is not None:
            self.future = self.worker.submit(fuse, self.grid, self.pending, self.clearance, self.latest)
            self.pending = None

    def valid(self, now):
        return self.latest is not None and 0 <= now - self.latest.receipt_wall <= .75

    def reset(self):
        self.future = self.pending = self.latest = None
        self.last_stamp_ns = 0

    def close(self):
        self.worker.shutdown(wait=True, cancel_futures=True)


def trajectory_clear(grid, mask, samples):
    relative = (samples - grid.origin) / grid.cell
    if np.any(relative < 0) or np.any(relative >= [grid.width, grid.height]):
        return False
    cells = relative.astype(np.intp)
    x, y = cells.T
    # Samples are at <= 50 ms intervals and bounded to <= 0.30 m/s. Check
    # the corner-adjacent cells too, matching Grid.line_clear's corner rule.
    return (mask[y, x].all() and mask[y[1:], x[:-1]].all() and mask[y[:-1], x[1:]].all())

"""Convert independent ROGMap obstacle observations to the immutable planning grid."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import hashlib
import math

import numpy as np
from scipy.ndimage import distance_transform_edt, find_objects, label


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
    history: tuple = ()
    predicted_cells: int = 0


def predict(blocked, fresh, cell, stamp, previous):
    """Sweep isolated returns for 0.8 s. Never feed predictions back as hits."""
    labels, _ = label(fresh, np.ones((3, 3)))
    groups = []
    for i, box in enumerate(find_objects(labels), 1):
        if max(b.stop-b.start for b in box)*cell > .85:
            continue
        y, x = np.nonzero(labels[box] == i)
        if len(y) >= 3:
            groups.append((y+box[0].start, x+box[1].start))
    centers = tuple((float(y.mean()), float(x.mean())) for y,x in groups)
    # Retain compact centroids only. A time window avoids differentiating
    # adjacent quantized cells and keeps the estimator independent of wall time.
    history = tuple((t, c) for t, c in (previous.history if previous else ())
                    if 0 < stamp-t <= 650_000_000)
    if history and stamp-history[0][0] >= 350_000_000:
        anchor, old = history[0]
        dt = (stamp-anchor)*1e-9
        radius = .6*dt/cell
        for center, (y, x) in zip(centers, groups):
            matches = [c for c in old if math.dist(c, center) <= radius]
            if len(matches) != 1 or sum(math.dist(matches[0], c) <= radius for c in centers) != 1:
                continue
            shift = (np.array(center)-matches[0])*(.8/dt)
            if np.linalg.norm(shift)*cell < .06:
                continue
            for dy, dx in np.rint(np.linspace((0,0), shift, 1+math.ceil(max(abs(shift))))).astype(int):
                rows, cols = y+dy, x+dx
                valid = (rows >= 0) & (cols >= 0) & (rows < blocked.shape[0]) & (cols < blocked.shape[1])
                blocked[rows[valid], cols[valid]] = True
    return history + ((stamp, centers),)


def fuse(grid, observation, clearance, previous=None, unknown_clear_ns=2_000_000_000, *, predictive=False):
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
    count = int(blocked.sum())
    history = ()
    if predictive:
        fresh = np.zeros_like(blocked)
        fresh[y[occupied]//subdivision, x[occupied]//subdivision] = True
        history = predict(blocked, fresh & grid.prior_free, grid.cell, observation.stamp_ns, previous)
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
                   count, observed, last_occupied_ns, history, int(blocked.sum())-count)


class LiveProjection:
    """One preprocessing thread, one pending observation, no control-thread grid conversions."""

    def __init__(self, grid, clearance, predictive=False):
        self.predictive = predictive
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
            self.future = self.worker.submit(fuse, self.grid, self.pending, self.clearance, self.latest,
                                             predictive=self.predictive)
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

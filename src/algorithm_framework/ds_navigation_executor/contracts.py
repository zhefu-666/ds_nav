"""Contracts shared by the navigation host and its isolated planning process."""
from dataclasses import dataclass
from math import atan2, cos, isfinite, sin
from typing import NamedTuple

import numpy as np


def angle_error(target, current):
    return atan2(sin(target - current), cos(target - current))


class State(NamedTuple):
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    omega: float


@dataclass(frozen=True)
class Request:
    run_id: str
    task_id: str
    epoch: int
    request_id: int
    map_version: str
    state: State
    goal: tuple[float, float, float]
    measurement_ns: int
    deadline: float
    map_revision: str | None = None
    frame: str = 'map'
    schema_version: int = 1


@dataclass(frozen=True)
class Trajectory:
    request: Request
    trajectory_id: str
    generated_ns: int
    start_ns: int
    expires_ns: int
    times: np.ndarray
    # Columns are x, y, vx, vy, ax, ay, unwrapped yaw, yaw rate in SI units.
    samples: np.ndarray
    capabilities: tuple[str, ...] = ('position', 'velocity', 'acceleration', 'yaw', 'yaw_rate')

    def validate(self):
        if (
            self.request.schema_version != 1 or self.request.frame != 'map'
            or self.request.measurement_ns > self.generated_ns
            or self.generated_ns > self.start_ns or not len(self.times)
            or self.times[0] != 0 or self.samples.shape != (len(self.times), 8)
            or not np.isfinite(self.times).all() or not np.isfinite(self.samples).all()
            or not np.all(np.diff(self.times) > 0)
            or self.expires_ns < self.start_ns + round(self.times[-1] * 1e9)
        ):
            raise ValueError('invalid timed trajectory')
        self.times.setflags(write=False)
        self.samples.setflags(write=False)

    def reference(self, now_ns, offsets):
        phase = (now_ns - self.start_ns) / 1e9 + offsets
        columns = (0, 1, 6, 2, 3, 7)
        return np.column_stack([np.interp(phase, self.times, self.samples[:, col])
                                for col in columns])


def body_velocity(command, yaw, speed_limit, yaw_limit):
    x, y, omega = command
    if not all(isfinite(value) for value in command):
        raise ValueError('non-finite candidate velocity')
    length = (x * x + y * y) ** .5
    if length > speed_limit:
        x, y = x * speed_limit / length, y * speed_limit / length
    return (cos(yaw) * x + sin(yaw) * y,
            -sin(yaw) * x + cos(yaw) * y,
            max(-yaw_limit, min(yaw_limit, omega)))

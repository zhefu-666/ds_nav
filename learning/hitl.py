#!/usr/bin/env python3
"""Run a recorded arena duel with live or scripted takeover (same flags as sim_rm_arena_duel).

Keyboard: m manual, p auto, w/s drive, a/d turn, j/l aim, i/k pitch,
c/v crouch/stand, space fire, x stop. Drive keys expire after 250 ms.
Script: JSON list of full command snapshots, e.g.
[{"time_s":3,"mode":"manual","cmd_vel":[0.08,0,0]}, {"time_s":5,"mode":"auto"}].
"""
from dataclasses import dataclass, replace
import json
import math
import os
from pathlib import Path
import select
import sys
import termios
import time
import tty

import numpy as np

from rmul.tactics import reward
from learning.decision_interface import TacticalDecision

ZERO = (0., 0., 0.)


@dataclass(frozen=True)
class HumanCommand:
    mode: str = 'auto'
    cmd_vel: tuple = ZERO
    aim_yaw_rad: float = 0.
    aim_pitch_rad: float = 0.
    fire: bool = False
    target_height_m: float | None = None

    def __post_init__(self):
        if (self.mode not in ('manual', 'auto') or len(self.cmd_vel) != 3
                or not all(type(x) in (int, float) and math.isfinite(x) for x in self.cmd_vel)
                or self.target_height_m is not None and not .20 <= self.target_height_m <= .38):
            raise ValueError('invalid manual command')
        object.__setattr__(self, 'cmd_vel', tuple(map(float, self.cmd_vel)))
        self.decision(ZERO)

    def decision(self, pose):
        return TacticalDecision('hold', pose, target_height_m=self.target_height_m,
                                aim_yaw_rad=self.aim_yaw_rad, aim_pitch_rad=self.aim_pitch_rad, fire=self.fire)


class ScriptedDemo:
    def __init__(self, events):
        self.events = []
        previous = -1.
        for event in events:
            stamp = event['time_s']
            if not math.isfinite(stamp) or stamp < 0 or stamp <= previous:
                raise ValueError('expected strictly increasing nonnegative demo times')
            command = HumanCommand(**{k: v for k, v in event.items() if k != 'time_s'})
            self.events.append((stamp, command))
            previous = stamp

    def __call__(self, elapsed):
        return next((cmd for stamp, cmd in reversed(self.events) if elapsed + 1e-9 >= stamp), HumanCommand())


class Keyboard:
    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.attrs = termios.tcgetattr(self.fd) if os.isatty(self.fd) else None
        if self.attrs:
            tty.setcbreak(self.fd)
        self.current, self.deadline = HumanCommand(), 0.
        return self

    def __exit__(self, *_):
        if self.attrs:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.attrs)

    def __call__(self, elapsed):
        now = time.monotonic()
        cmd = replace(self.current, fire=False)
        if now >= self.deadline:
            cmd = replace(cmd, cmd_vel=ZERO)
        if select.select([self.fd], [], [], 0)[0]:
            keys = os.read(self.fd, 64).decode(errors='ignore')
            if not keys:
                raise EOFError('teleop input closed')
            for key in keys:
                if key in 'mp':
                    cmd = HumanCommand('manual' if key == 'm' else 'auto')
                elif cmd.mode == 'manual':
                    if key in 'wsadx':
                        self.deadline = now + .25
                        cmd = replace(cmd, cmd_vel=(.12*((key == 'w')-(key == 's')), 0.,
                                                    .35*((key == 'a')-(key == 'd'))))
                    elif key in 'jl':
                        cmd = replace(cmd, aim_yaw_rad=math.remainder(cmd.aim_yaw_rad +
                                      (.08 if key == 'j' else -.08), math.tau))
                    elif key in 'ik':
                        cmd = replace(cmd, aim_pitch_rad=max(-.18, min(.18, cmd.aim_pitch_rad +
                                      (.02 if key == 'i' else -.02))))
                    elif key in 'cv':
                        cmd = replace(cmd, target_height_m=.20 if key == 'c' else .38)
                    elif key == ' ':
                        cmd = replace(cmd, fire=True)
        self.current = cmd
        return cmd


class EpisodeRecorder:
    """Pair each command at t with the next referee frame. No pickled arrays."""
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.path = self.directory / 'episodes.jsonl'
        self.npz = self.directory / 'transitions.npz'
        if self.npz.exists():
            raise FileExistsError(self.npz)
        self.stream = self.path.open('x', buffering=1)
        self.pending = {}

    def begin(self, name, stamp, state, obs, decision, manual_vel=None):
        if name in self.pending:
            raise RuntimeError('missing next referee frame')
        self.pending[name] = (stamp, state.copy(), obs, decision, manual_vel)

    def advance(self, frame, auto_vel, done=False):
        for name, (stamp, state, obs, decision, manual_vel) in self.pending.items():
            dt = frame['time'] - stamp
            if not math.isclose(dt, .05, abs_tol=1e-7):
                raise ValueError('non-contiguous referee frames')
            vel = manual_vel if manual_vel is not None else auto_vel.get(name, ZERO)
            row = dict(t_sim=stamp, robot_ns='/' + name, obs_vector=obs.to_vector().tolist(),
                       obs_dict=obs.to_dict(), action_cmd_vel=vel, action_decision=decision.to_dict(),
                       control_source=obs.control_source, reward=reward(state, frame['robots'][name], dt,
                                                                      obs.self_height), done=done)
            self.stream.write(json.dumps(row, allow_nan=False, separators=(',', ':')) + '\n')
        self.pending.clear()

    def close(self):
        self.stream.close()
        with self.path.open() as stream:
            rows = [json.loads(line) for line in stream]
        if not rows:
            return 0
        arrays = {k: np.asarray([json.dumps(r[k], separators=(',', ':')) if isinstance(r[k], dict)
                                 else r[k] for r in rows]) for k in rows[0]}
        with self.npz.open('xb') as output:
            np.savez_compressed(output, **arrays)
        return len(rows)

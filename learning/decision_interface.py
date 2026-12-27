"""Portable 1v1 contract. SI units, map poses, body twists and chassis-relative aim.

Observation order: pose(3), twist(3), height, hp, heat, ammo, visible opponent
pose(3, zero when absent), LOS, own/enemy zone seconds, source index, profile
index, elapsed seconds. Model output: six intent logits, fire logit, yaw and
pitch residuals in radians. Waypoints and armor targeting are injected by the
arena, never inferred from hidden state.
"""
from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

import numpy as np

SOURCES = ('ai_bt', 'rl_policy', 'human_teleop')
PROFILES = tuple('ABCDEF')
INTENTS = ('patrol', 'flank', 'engage', 'retreat_heal', 'tunnel_cross', 'hold')
OBS_DIM, OUTPUT_DIM = 19, 9
Pose = tuple[float, float, float]


def _schema(**fields):
    return {'$schema': 'https://json-schema.org/draft/2020-12/schema',
            'type': 'object', 'additionalProperties': False,
            'properties': fields, 'required': list(fields)}


def _array(n):
    return dict(type='array', minItems=n, maxItems=n, items=dict(type='number'))


_NONNEG = dict(type='number', minimum=0)
OBSERVATION_SCHEMA = _schema(
    self_pose=_array(3), self_vel=_array(3), self_height=_NONNEG, hp=_NONNEG, heat=_NONNEG,
    ammo=dict(type='integer', minimum=0), opponent_pose=dict(anyOf=[_array(3), dict(type='null')]),
    line_of_sight_clear=dict(type='boolean'), zone_scores=_array(2), control_source=dict(enum=list(SOURCES)),
    active_profile=dict(enum=list(PROFILES)), match_time_s=_NONNEG)
OBSERVATION_SCHEMA['if'] = {'properties': {'line_of_sight_clear': {'const': True}}}
OBSERVATION_SCHEMA['then'] = {'properties': {'opponent_pose': _array(3)}}
OBSERVATION_SCHEMA['else'] = {'properties': {'opponent_pose': {'type': 'null'}}}
DECISION_SCHEMA = _schema(
    intent=dict(enum=list(INTENTS)), goal_pose=_array(3), requested_profile=dict(enum=[None, *PROFILES]),
    target_height_m=dict(type=['number', 'null'], exclusiveMinimum=0),
    aim_yaw_rad=dict(type='number', minimum=-math.pi, maximum=math.pi),
    aim_pitch_rad=dict(type='number', minimum=-.18, maximum=.18), fire=dict(type='boolean'))


def _numbers(values, size):
    if len(values) != size or not all(isinstance(v, (int, float, np.integer, np.floating))
                                      and not isinstance(v, bool) and math.isfinite(v) for v in values):
        raise ValueError('invalid numeric vector')
    return tuple(map(float, values))


@dataclass(frozen=True)
class TacticalObservation:
    self_pose: Pose
    self_vel: Pose
    self_height: float
    hp: float
    heat: float
    ammo: int
    opponent_pose: Pose | None
    line_of_sight_clear: bool
    zone_scores: tuple[float, float]
    control_source: str
    active_profile: str
    match_time_s: float

    def __post_init__(self):
        for key, size in [('self_pose', 3), ('self_vel', 3), ('zone_scores', 2)]:
            object.__setattr__(self, key, _numbers(getattr(self, key), size))
        if self.opponent_pose is not None:
            object.__setattr__(self, 'opponent_pose', _numbers(self.opponent_pose, 3))
        if (self.line_of_sight_clear is not (self.opponent_pose is not None)
                or self.control_source not in SOURCES or self.active_profile not in PROFILES
                or type(self.ammo) is not int or self.ammo < 0
                or min(_numbers((self.self_height, self.hp, self.heat, self.match_time_s), 4)) < 0):
            raise ValueError('invalid tactical observation')

    def to_dict(self):
        return asdict(self)

    def to_vector(self):
        return np.array((*self.self_pose, *self.self_vel, self.self_height, self.hp, self.heat, self.ammo,
                         *(self.opponent_pose or (0., 0., 0.)), self.line_of_sight_clear, *self.zone_scores,
                         SOURCES.index(self.control_source), PROFILES.index(self.active_profile),
                         self.match_time_s), dtype=np.float64)

    @classmethod
    def from_vector(cls, vector):
        v = _numbers(vector, OBS_DIM)
        if (v[13] not in (0, 1) or (not v[13] and any(v[10:13])) or not v[9].is_integer()
                or v[16] not in range(len(SOURCES)) or v[17] not in range(len(PROFILES))):
            raise ValueError('invalid observation encoding')
        return cls(v[:3], v[3:6], *v[6:9], int(v[9]), v[10:13] if v[13] else None,
                   bool(v[13]), v[14:16], SOURCES[int(v[16])], PROFILES[int(v[17])], v[18])


@dataclass(frozen=True)
class TacticalDecision:
    intent: str
    goal_pose: Pose
    requested_profile: str | None = None
    target_height_m: float | None = None
    aim_yaw_rad: float = 0.
    aim_pitch_rad: float = 0.
    fire: bool = False

    def __post_init__(self):
        object.__setattr__(self, 'goal_pose', _numbers(self.goal_pose, 3))
        yaw, pitch = _numbers((self.aim_yaw_rad, self.aim_pitch_rad), 2)
        if (self.intent not in INTENTS or self.requested_profile not in (None, *PROFILES)
                or type(self.fire) is not bool or abs(yaw) > math.pi or abs(pitch) > .18
                or (self.target_height_m is not None and _numbers([self.target_height_m], 1)[0] <= 0)):
            raise ValueError('invalid tactical decision')

    def to_dict(self):
        return asdict(self)


class TacticalPolicy(ABC):
    def __init__(self, waypoints=None, aim=None):
        self.waypoints = dict(waypoints or {})
        self.aim = aim
        self.reset()

    def reset(self):
        self.last_fire = -math.inf
        self.retreating = False

    @abstractmethod
    def act(self, obs: TacticalObservation) -> TacticalDecision:
        ...

    def _decision(self, obs, intent, trigger=True, yaw=0., pitch=0.):
        target = obs.opponent_pose
        if target is not None:
            x, y, heading = obs.self_pose
            yaw += (self.aim(obs.self_pose, target) if self.aim else
                    math.atan2(target[1]-y, target[0]-x) - heading)
        fire = bool(trigger and target is not None and obs.hp > 0 and obs.ammo and obs.heat <= 90
                    and obs.match_time_s - self.last_fire >= 1.55)
        if fire:
            self.last_fire = obs.match_time_s
        goal = self.waypoints.get(intent, target if intent == 'engage' and target else obs.self_pose)
        return TacticalDecision(intent, goal, target_height_m=.20 if intent == 'tunnel_cross' else None,
                                aim_yaw_rad=math.remainder(yaw, math.tau),
                                aim_pitch_rad=max(-.18, min(.18, pitch)), fire=fire)


class RuleBasedTacticalPolicy(TacticalPolicy):
    """Duel hysteresis. The navigation host can supply an explicit arrival acknowledgement."""
    def reset(self):
        super().reset()
        self.arrived = None
        self.opponent_alive = True

    def act(self, obs):
        if obs.hp <= 100:
            self.retreating = True
        elif obs.hp >= 300:
            self.retreating = False
        if self.retreating:
            return self._decision(obs, 'retreat_heal', False)
        if not self.opponent_alive:
            return self._decision(obs, 'patrol', False)
        arrived = self.arrived
        if arrived is None:
            arrived = math.dist(obs.self_pose[:2], self.waypoints.get('flank', obs.self_pose)[:2]) < .15
        return self._decision(obs, 'engage' if arrived and obs.line_of_sight_clear else 'flank')


class ScriptedOrOnnxRlPolicy(TacticalPolicy):
    """JSON layers use W[out,in], b[out], tanh between layers. ONNX uses [1,19] float32."""
    def __init__(self, path=None, **kwargs):
        super().__init__(**kwargs)
        self.session = None
        if path is None:
            # Seed policy: flank until visible, then engage. Low HP favors retreat.
            w = np.zeros((2, OBS_DIM))
            w[0, 13], w[1, 7] = 2., -.04
            out = np.zeros((OUTPUT_DIM, 2))
            out[2, 0], out[3, 1] = 3., 6.
            self.layers = [(w, np.array([0., 4.5])), (out, np.array([0., 1., 0., 0., 0., 0., 1., 0., 0.]))]
        elif Path(path).suffix.lower() == '.onnx':
            import onnxruntime as ort
            options = ort.SessionOptions()
            options.intra_op_num_threads = 1
            self.session = ort.InferenceSession(str(path), options, providers=['CPUExecutionProvider'])
            self.input_name, = [i.name for i in self.session.get_inputs()]
        else:
            data = json.loads(Path(path).read_text())
            if data.get('version', 1) != 1:
                raise ValueError('unknown policy version')
            self.layers = []
            width = OBS_DIM
            for layer in data.get('layers', [data]):
                w, b = (np.asarray(layer[key], dtype=float) for key in ('weights', 'bias'))
                if (b.ndim != 1 or not b.size or w.shape != (b.size, width)
                        or not np.isfinite(w).all() or not np.isfinite(b).all()):
                    raise ValueError('invalid policy layer')
                self.layers.append((w, b))
                width = b.size
            if width != OUTPUT_DIM:
                raise ValueError('invalid policy output width')

    def export_json(self, path):
        if self.session is not None:
            raise ValueError('only numpy weights can be exported')
        data = dict(version=1, layers=[dict(weights=w.tolist(), bias=b.tolist()) for w, b in self.layers])
        Path(path).write_text(json.dumps(data, allow_nan=False) + '\n')

    def logits(self, obs):
        x = obs.to_vector()
        if self.session is not None:
            output, = self.session.run(None, {self.input_name: x[None].astype(np.float32)})
            if output.shape != (1, OUTPUT_DIM):
                raise ValueError('invalid ONNX output shape')
            x = output[0]
        else:
            for i, (w, b) in enumerate(self.layers):
                x = w @ (np.tanh(x) if i else x) + b
        if not np.isfinite(x).all():
            raise ValueError('non-finite policy output')
        return x

    def act(self, obs):
        y = self.logits(obs)
        intent = INTENTS[int(y[:len(INTENTS)].argmax())]
        return self._decision(obs, intent, y[6] > 0, float(y[7]), float(y[8]))

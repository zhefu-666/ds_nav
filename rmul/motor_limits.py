"""Optional output-shaft envelope for the offline LG direct-drive hinge model."""
import numpy as np


class MotorLimits:
    def __init__(self, model, specs):
        # Each entry is (stall Nm, no-load rad/s, electrical W, efficiency).
        if not specs:
            raise ValueError('provide at least one actuator')
        ids = np.array([model.actuator(name).id for name in specs])
        values = np.asarray(list(specs.values()), dtype=float)
        if (
            values.shape != (len(ids), 4)
            or not np.isfinite(values).all()
            or (values <= 0).any()
            or (values[:, 3] > 1).any()
        ):
            raise ValueError('expected positive Nm, rad/s, W and efficiency in (0,1]')
        joints = model.actuator_trnid[ids, 0]
        # MuJoCo mjTRN_JOINT=0, mjJNT_HINGE=3. No tendon or reduction inference.
        if (
            (model.actuator_trntype[ids] != 0).any()
            or (model.jnt_type[joints] != 3).any()
            or (model.actuator_gear[ids, 0] != 1).any()
        ):
            raise ValueError('expected unit-gear hinge transmissions')
        self.ids = ids
        self.dofs = model.jnt_dofadr[joints]
        self.stall, self.speed, watts, eta = values.T
        self.power = watts * eta
        self.bounds = model.actuator_forcerange[ids].copy()
        self.bounds[~model.actuator_forcelimited[ids].astype(bool)] = [-np.inf, np.inf]
        if (self.bounds[:, 0] > 0).any() or (self.bounds[:, 1] < 0).any():
            raise ValueError('force range must include zero')
        model.actuator_forcelimited[ids] = 1

    def apply(self, model, data):
        omega = data.qvel[self.dofs]
        # Braking retains the stall cap. Only positive work draws drive power.
        limit = np.minimum(
            self.stall * np.maximum(0.0, 1.0 - abs(omega) / self.speed),
            self.power / np.maximum(abs(omega), 1e-12),
        )
        model.actuator_forcerange[self.ids, 0] = np.maximum(
            self.bounds[:, 0], -np.where(omega < 0, limit, self.stall)
        )
        model.actuator_forcerange[self.ids, 1] = np.minimum(
            self.bounds[:, 1], np.where(omega > 0, limit, self.stall)
        )

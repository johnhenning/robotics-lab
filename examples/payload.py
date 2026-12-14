"""Reconstruct TQC inputs from Humanoid-v5 state and two reference models."""

from copy import copy
from math import atan2, cos, hypot, sin

import gymnasium as gym
import mujoco as mj
import numpy as np
from robotics_sim.conditions import set_conditions


def reference(payload: float) -> tuple[mj.MjModel, int]:
    """Create a private reference with stock friction, independent of the trial."""
    with gym.make("Humanoid-v5") as env:
        sim = env.unwrapped
        set_conditions(sim.model, sim.data, payload=payload)
        return sim.model, sim.frame_skip


def predict(model: mj.MjModel, skip: int, state: np.ndarray, action: np.ndarray) -> np.ndarray:
    """Predict velocity after the first action. World X and Y are omitted in Humanoid-v5."""
    data = mj.MjData(model)
    data.qpos[2:] = state[:22]
    data.qvel[:] = state[22:]
    data.ctrl[:] = action
    mj.mj_forward(model, data)
    mj.mj_step(model, data, nstep=skip)
    return data.qvel.copy()


class _PayloadResponse:
    """Forward model for a stock torso with proportional inertia and an axial shift."""

    def __init__(self, stock: mj.MjModel, skip: int) -> None:
        self.model = copy(stock)
        self.data = mj.MjData(self.model)
        self.skip = skip
        self.i = mj.mj_name2id(stock, mj.mjtObj.mjOBJ_BODY, "torso")
        if self.i < 1:
            raise ValueError("Expected stock Humanoid-v5 torso")
        self.total = float(mj.mj_getTotalmass(stock))
        self.m0 = float(stock.body_mass[self.i])
        self.pos = stock.body_ipos[self.i].copy()
        self.inertia = stock.body_inertia[self.i].copy()
        self.q = stock.body_iquat[self.i].copy()
        if self.m0 <= 0.0 or any(self.q[[1, 3]] != 0.0) or self.inertia[0] <= self.inertia[2]:
            raise ValueError("Expected stock Humanoid-v5 torso axes")

    def configure(self, p: float, x: float) -> None:
        # In this private stock model the principal frame rotates around Y only.
        m, d, i = self.model, self.data, self.i
        added = p * self.total
        m.body_mass[i] = self.m0 + added
        m.body_ipos[i, 0] = self.pos[0] + added / (self.m0 + added) * x
        a, b, c = self.inertia * (1.0 + added / self.m0)
        if x == 0.0 or added == 0.0:
            m.body_inertia[i] = [a, b, c]
            m.body_iquat[i] = self.q
        else:
            cos0 = 1.0 - 2 * self.q[2] ** 2
            sin0 = 2 * self.q[0] * self.q[2]
            parallel = self.m0 * added / (self.m0 + added) * x * x
            xx = a * cos0 * cos0 + c * sin0 * sin0
            zz = a * sin0 * sin0 + c * cos0 * cos0 + parallel
            xz = (c - a) * sin0 * cos0
            spread = hypot(xx - zz, 2 * xz)
            half = 0.25 * atan2(-2 * xz, xx - zz)
            m.body_inertia[i] = [(xx + zz + spread) / 2, b + parallel, (xx + zz - spread) / 2]
            m.body_iquat[i] = [cos(half), 0.0, sin(half), 0.0]
        mj.mj_setConst(m, d)
        mj.mj_resetData(m, d)

    def response(self, state: np.ndarray, action: np.ndarray, p: float, x: float) -> np.ndarray:
        self.configure(p, x)
        m, d = self.model, self.data
        d.qpos[2:] = state[:22]
        d.qvel[:] = state[22:]
        d.ctrl[:] = action
        mj.mj_forward(m, d)
        mj.mj_step(m, d, nstep=self.skip)
        return d.qvel.copy()

    def identify(
        self,
        initial: np.ndarray,
        action: np.ndarray,
        velocity: np.ndarray,
        estimate: float,
    ) -> tuple[float | None, float | None]:
        """Three bounded Gauss-Newton steps on the first velocity response."""

        def response(p: float, x: float) -> np.ndarray:
            return self.response(initial, action, p, x)

        p = float(np.clip(estimate, 0.0, 0.25))
        x = 0.0
        for _ in range(3):
            # With no appreciable load, offset is unobservable.
            if p < 0.001:
                return p, None
            base = response(p, x)
            residual = velocity - base
            hp = 0.0005 if p < 0.2495 else -0.0005
            hx = 0.0005 if x < 0.0795 else -0.0005
            a = (response(p + hp, x) - base) / hp
            b = (response(p, x + hx) - base) / hx
            aa, ab, bb = a @ a, a @ b, b @ b
            ar, br = a @ residual, b @ residual
            det = aa * bb - ab * ab
            if not np.isfinite(det) or det <= 1e-9 * aa * bb or min(aa, bb) < 1e-10:
                return None, None
            dp = (ar * bb - br * ab) / det
            dx = (br * aa - ar * ab) / det
            if not np.isfinite(dp) or not np.isfinite(dx):
                return None, None
            p = float(np.clip(p + np.clip(dp, -0.04, 0.04), 0.0, 0.25))
            x = float(np.clip(x + np.clip(dx, -0.04, 0.04), -0.08, 0.08))
        return p, x if p >= 0.001 else None


class BlindPayload:
    """One episode. Accept only the 22 generalized positions and 23 velocities."""

    def __init__(self, *, identify: bool = False) -> None:
        self._identify = identify
        self.identified_payload: float | None = None
        self.identified_offset_m: float | None = None
        self.stock, self.skip = reference(0.0)
        self.data = mj.MjData(self.stock)
        self.previous = np.zeros(17)
        self.initial: np.ndarray | None = None
        self.estimate: float | None = None
        self.gain = np.float32(1.0)
        self.adjustment = 0.0

    def calibrate(self, initial: np.ndarray, velocity: np.ndarray) -> None:
        # Project the first measured velocity change onto the difference
        # between independent models at zero and ten percent added mass.
        heavy, skip = reference(0.1)
        base = predict(self.stock, self.skip, initial, self.previous)
        delta = predict(heavy, skip, initial, self.previous) - base
        signal = delta @ delta
        if not np.isfinite(signal) or signal <= 1e-10:
            raise ValueError("Insufficient excitation to estimate added mass")
        estimate = float(0.1 * ((velocity - base) @ delta) / signal)
        if not np.isfinite(estimate):
            raise ValueError("Invalid load estimate")
        self.estimate = estimate
        self.gain = np.float32(1.0 + np.clip(2.0 * estimate, 0.0, 0.35))
        fraction = (float(self.gain) - 1.0) / 2.0
        self.adjustment = float(0.30 * np.clip((fraction - 0.125) / 0.015, 0.0, 1.0))

        if self._identify:
            # Diagnostic only. Neither output enters the actor or gain calculation.
            model = _PayloadResponse(self.stock, self.skip)
            self.identified_payload, self.identified_offset_m = model.identify(
                initial, self.previous, velocity, estimate
            )

    def reconstruct(self, state: np.ndarray) -> np.ndarray:
        if (
            not isinstance(state, np.ndarray)
            or state.shape != (45,)
            or state.dtype.kind != "f"
            or not np.isfinite(state).all()
            # Gym reset adds noise to the raw root quaternion before integration.
            or not 0.75 <= np.linalg.norm(state[1:5]) <= 1.25
        ):
            raise ValueError(
                "Expected 45 finite Humanoid-v5 state values with a valid root quaternion"
            )
        if self.initial is None:
            self.initial = state.copy()
        elif self.estimate is None:
            self.calibrate(self.initial, state[22:])

        # Reconstruct inertias, velocities, actuator forces and contact forces
        # using the unloaded model. The trial's privileged fields never enter.
        d = self.data
        d.qpos[2:] = state[:22]
        d.qvel[:] = state[22:]
        d.ctrl[:] = self.previous
        d.qacc_warmstart[:] = 0.0
        mj.mj_forward(self.stock, d)
        mj.mj_rnePostConstraint(self.stock, d)
        obs = np.concatenate(
            (
                state,
                d.cinert[1:].ravel(),
                d.cvel[1:].ravel(),
                d.qfrc_actuator[6:],
                d.cfrc_ext[1:].ravel(),
            )
        )
        # Offset the actor's root vertical velocity after model evaluation.
        obs[24] -= self.adjustment
        return obs

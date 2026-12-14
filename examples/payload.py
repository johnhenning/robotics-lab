"""Reconstruct TQC inputs from Humanoid-v5 state and two reference models."""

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


class BlindPayload:
    """One episode. Accept only the 22 generalized positions and 23 velocities."""

    def __init__(self) -> None:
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

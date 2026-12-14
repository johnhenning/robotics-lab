"""Deterministic Humanoid-v5 actors. Only the numeric arrays cross into Studio."""

from __future__ import annotations

import hashlib
import math
import os
from pathlib import Path

import numpy as np

DIGESTS = {
    "tqc": "2057082ae529dd84c064a9ea7498f5b93d9c266805e5ac732d9887ebcb399344",
    "ppo": "755ad326e77e3d209961ee4f9938e7474c94ffded2749844b1048379e4ee4b03",
}
REVISIONS = {
    "tqc": "77a807566ae929091a6a72183281e06dd669cee3",
    "ppo": "87f07b2eaf765844abe69db5e9fa8e58dcadde0e",
}


# The experimental policies use the same verified checkpoint as baseline TQC.
LOAD_VARIANTS = ("tqc-load", "tqc-identify")
TQC_VARIANTS = ("tqc-ramp", "tqc-soft", "tqc-ballast", "tqc-mirror", "tqc-track", *LOAD_VARIANTS)
for variant in TQC_VARIANTS:
    DIGESTS[variant] = DIGESTS["tqc"]
    REVISIONS[variant] = REVISIONS["tqc"]


def _path(name: str, root: Path) -> Path:
    checkpoint = "tqc" if name in TQC_VARIANTS else name
    return root / ("humanoid-" + checkpoint) / "actor.npz"


def compensate_ballast(obs: np.ndarray) -> tuple[np.ndarray, float]:
    """Restore the stock Humanoid-v5 observation basis using only the observed mass."""
    if obs.shape != (348,):
        raise ValueError("Expected Humanoid-v5 observation")
    torso, total = 8.907462370478262, 42.11603049212989
    added = obs[54] - torso
    if not -1e-9 <= added <= total * 0.25 + 1e-9:
        raise ValueError("Unexpected Humanoid torso mass")
    if added <= 1e-9:
        return obs, 1.0
    out = obs.copy()
    before = obs[45:175].reshape(-1, 10)
    after = out[45:175].reshape(-1, 10)
    # Translate inertia and first moments to the nominal center of mass.
    shift = added / total / obs[54] * obs[51:54]
    x, y, z = shift
    sx, sy, sz, m = before[:, 6:].T
    after[:, 0] += 2 * (y * sy + z * sz) + m * (y * y + z * z)
    after[:, 1] += 2 * (x * sx + z * sz) + m * (x * x + z * z)
    after[:, 2] += 2 * (x * sx + y * sy) + m * (x * x + y * y)
    after[:, 3] -= x * sy + y * sx + m * x * y
    after[:, 4] -= x * sz + z * sx + m * x * z
    after[:, 5] -= y * sz + z * sy + m * y * z
    after[:, 6:9] += m[:, None] * shift
    after[0] *= torso / obs[54]
    velocities = out[175:253].reshape(-1, 6)
    velocities[:, 3:] -= np.cross(velocities[:, :3], shift)
    return out, float(1.0 + added / total)


def _mirror_joints(joints: np.ndarray, *, actuators: bool = False) -> np.ndarray:
    """Swap legs and arms, accounting for the different abdominal motor order."""
    out = joints[[0, 1, 2, 7, 8, 9, 10, 3, 4, 5, 6, 14, 15, 16, 11, 12, 13]]
    out[[1 if actuators else 0, 2, 11, 12, 14, 15]] *= -1
    return out


def mirror_observation(obs: np.ndarray) -> np.ndarray:
    """Reflect Humanoid-v5 observations across XZ, including both legs and arms."""
    if obs.shape != (348,):
        raise ValueError("Expected Humanoid-v5 observation")
    out = obs.copy()
    out[[2, 4, 23, 25, 27]] *= -1
    for start in (5, 28, 253):
        out[start : start + 17] = _mirror_joints(obs[start : start + 17])
    bodies = [0, 1, 2, 6, 7, 8, 3, 4, 5, 11, 12, 9, 10]
    for start, width, negate in (
        (45, 10, [3, 5, 7]),  # XY, YZ and Y first moment
        (175, 6, [0, 2, 4]),  # Angular and linear velocities
        (270, 6, [0, 2, 4]),  # Torques and forces
    ):
        end = start + 13 * width
        block = obs[start:end].reshape(13, width)[bodies]
        block[:, negate] *= -1
        out[start:end] = block.ravel()
    return out


def ramp_observation(
    obs: np.ndarray, step: int, *, soft: bool = False, offset: float = 0.0
) -> np.ndarray:
    """Rotate the observation basis over 200 calls, or 100 with smooth onset."""
    p = min(1.0, step / 100)
    angle = -0.22 * ((3 - 2 * p) * p**2) + offset if soft else -0.198 * min(1.0, step / 200)
    x = obs.copy()
    a, b = math.cos(angle / 2), math.sin(angle / 2)
    c, s = math.cos(angle), math.sin(angle)
    # Root quaternion and translational velocity. Joint coordinates stay local.
    w, i, j, k = obs[1:5]
    x[1:5] = (a * w - b * k, a * i - b * j, a * j + b * i, a * k + b * w)
    u, v = obs[22:24]
    x[22:24] = (c * u - s * v, s * u + c * v)

    # Rotate composite inertia tensors, first moments and world-space vectors.
    p = obs[45:175].reshape(-1, 10)
    q = x[45:175].reshape(-1, 10)
    xx, yy, xy = p[:, 0], p[:, 1], p[:, 3]
    q[:, 0] = c * c * xx + s * s * yy - 2 * c * s * xy
    q[:, 1] = s * s * xx + c * c * yy + 2 * c * s * xy
    q[:, 3] = c * s * (xx - yy) + (c * c - s * s) * xy
    for start, end, stride in (
        (49, 175, 10),  # XZ and YZ
        (51, 175, 10),  # first moments
        (175, 253, 3),  # body velocities
        (270, 348, 3),  # contact moments and forces
    ):
        x0, x1 = obs[start:end:stride], obs[start + 1 : end : stride]
        x[start:end:stride] = c * x0 - s * x1
        x[start + 1 : end : stride] = s * x0 + c * x1
    return x


def directory() -> Path:
    return Path(
        os.environ.get("ROBOLAB_POLICY_DIR", Path(__file__).resolve().parent.parent / "data")
    )


def available() -> list[str]:
    return [k for k in DIGESTS if _path(k, directory()).is_file()]


class Actor:
    def __init__(self, name: str, root: Path | None = None) -> None:
        if name not in DIGESTS:
            raise ValueError("Unknown actor")
        self.name = name
        self._steps = 0
        self._mirrored = False
        self._mirror_yaw = 0.0
        self.estimator = None
        self._estimated_y = self._filtered_vy = 0.0
        path = _path(name, root or directory())
        with np.load(path, allow_pickle=False) as arrays:
            self.weights = dict(arrays)
        digest = hashlib.sha256()
        for key in sorted(self.weights):
            digest.update(self.weights[key].tobytes())
        if digest.hexdigest() != DIGESTS[name]:
            raise ValueError("Unexpected actor weights")
        self.digest = digest.hexdigest()

    def action(self, observation: np.ndarray) -> np.ndarray:
        """Match the deterministic actor output for the standard 17 motor bounds."""
        if self.name in LOAD_VARIANTS:
            if self.estimator is None:
                from payload import BlindPayload

                self.estimator = BlindPayload(identify=self.name == "tqc-identify")
            observation = self.estimator.reconstruct(observation)
        if observation.shape != (348,) or not np.isfinite(observation).all():
            raise ValueError("Expected a finite Humanoid-v5 observation")
        p = self.weights
        gain = 1.0
        soft = self.name in ("tqc-soft", "tqc-mirror", "tqc-track")
        track = self.name == "tqc-track"
        if track and self._steps:
            # Humanoid-v5 uses 5 physics substeps of 3 ms per actor call.
            vy = float(observation[23])
            self._estimated_y += 0.015 * vy
            self._filtered_vy += 0.03 * (vy - self._filtered_vy)
        if self.name == "tqc-mirror" or track:
            # Latch once per episode using only the observed lateral velocity.
            if not self._mirrored and observation[23] < -0.85:
                self._mirrored = True
                self._mirror_yaw = -0.10
            if self._mirrored:
                observation = mirror_observation(observation)
        if self.estimator is not None:
            gain = self.estimator.gain
        if self.name == "tqc-ballast":
            observation, gain = compensate_ballast(observation)
        if self.name in TQC_VARIANTS:
            offset = self._mirror_yaw
            if track and self._steps >= 220:
                blend = min(1.0, (self._steps + 1 - 220) / 120)
                correction = 0.18 * self._estimated_y + 0.12 * self._filtered_vy
                offset += (-blend if self._mirrored else blend) * max(-0.1, min(0.1, correction))
            observation = ramp_observation(observation, self._steps + 1, soft=soft, offset=offset)
        if self.name != "ppo":
            # Frozen VecNormalize statistics, ReLU trunk, squashed mean.
            x = np.clip((observation - p["mean"]) / np.sqrt(p["var"] + 1e-8), -10, 10).astype(
                np.float32
            )
            x = np.maximum(0, x @ p["w1"] + p["b1"])
            x = np.maximum(0, x @ p["w2"] + p["b2"])
            y = np.tanh(x @ p["w3"] + p["b3"])
            act = np.float32(-0.4) + 0.5 * (y + 1) * np.float32(0.8)
        else:
            # SB3 MlpPolicy with default tanh hidden layers and clipped action means.
            x = np.tanh(observation.astype(np.float32) @ p["w1"] + p["b1"])
            x = np.tanh(x @ p["w2"] + p["b2"])
            act = np.clip(x @ p["w3"] + p["b3"], -0.4, 0.4)
        if gain > 1.0:
            act = np.clip(act * np.float32(gain), -0.4, 0.4)
        if act.shape != (17,) or not np.isfinite(act).all():
            raise ValueError("Invalid policy output")
        if self._mirrored:
            act = _mirror_joints(act, actuators=True)
            self._mirror_yaw *= 0.97
        if soft and self._steps < 10:
            act *= 0.8
        if self.estimator is not None:
            self.estimator.previous = act.copy()
        self._steps += 1
        return act

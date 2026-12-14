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


# The experimental policy uses the same verified checkpoint as baseline TQC.
DIGESTS["tqc-ramp"] = DIGESTS["tqc"]
REVISIONS["tqc-ramp"] = REVISIONS["tqc"]


def _path(name: str, root: Path) -> Path:
    checkpoint = "tqc" if name == "tqc-ramp" else name
    return root / ("humanoid-" + checkpoint) / "actor.npz"


def ramp_observation(obs: np.ndarray, step: int) -> np.ndarray:
    """Rotate the Humanoid-v5 world basis over the first 200 actor calls (1-based)."""
    angle = -0.198 * min(1.0, step / 200)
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
        if observation.shape != (348,) or not np.isfinite(observation).all():
            raise ValueError("Expected a finite Humanoid-v5 observation")
        p = self.weights
        if self.name == "tqc-ramp":
            observation = ramp_observation(observation, self._steps + 1)
        if self.name in ("tqc", "tqc-ramp"):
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
        if act.shape != (17,) or not np.isfinite(act).all():
            raise ValueError("Invalid policy output")
        self._steps += 1
        return act

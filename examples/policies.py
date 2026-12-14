"""Deterministic Humanoid-v5 actors. Only the numeric arrays cross into Studio."""

from __future__ import annotations

import hashlib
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


def directory() -> Path:
    return Path(
        os.environ.get("ROBOLAB_POLICY_DIR", Path(__file__).resolve().parent.parent / "data")
    )


def available() -> list[str]:
    return [k for k in DIGESTS if (directory() / ("humanoid-" + k) / "actor.npz").is_file()]


class Actor:
    def __init__(self, name: str, root: Path | None = None) -> None:
        if name not in DIGESTS:
            raise ValueError("Unknown actor")
        self.name = name
        path = (root or directory()) / ("humanoid-" + name) / "actor.npz"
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
        if self.name == "tqc":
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
        return act

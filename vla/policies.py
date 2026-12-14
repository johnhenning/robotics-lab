"""Explicit simulator policy registry. Imports stay lazy to keep the Mac worker small."""

from dataclasses import dataclass
from importlib import import_module
from typing import Protocol

import numpy as np


class Policy(Protocol):
    horizon: int

    def reset(self, seed: int) -> None: ...
    def chunk(self, obs: dict[str, np.ndarray], text: str) -> np.ndarray: ...


@dataclass(frozen=True)
class Spec:
    label: str
    module: str
    mode: str = "relative"

    @property
    def revision(self) -> str:
        return import_module("prepare" if self.module == "policy" else self.module).REVISION

    def load(self, seed: int, device: str) -> Policy:
        if device != "cuda" and self.module != "policy":
            raise ValueError("This policy requires the CUDA worker")
        return import_module(self.module).Policy(seed, device)


MODELS = {
    "smolvla": Spec("SmolVLA", "policy"),
    "pi05": Spec("π₀.₅", "pi05"),
    "xvla": Spec("X-VLA", "xvla", "absolute"),
    "openvla": Spec("OpenVLA 7B", "openvla"),
}

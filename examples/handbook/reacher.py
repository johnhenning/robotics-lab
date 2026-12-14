"""Check repeatable simulation steps with the Gymnasium Reacher arm."""

import argparse
import json
from collections.abc import Callable
from contextlib import closing
from typing import Any

import gymnasium as gym
import numpy as np


class Reach:
    def __init__(self, seed: int, policy: Callable[[np.ndarray], np.ndarray]) -> None:
        self.env = gym.make("Reacher-v5")
        self.policy = policy
        self.tick = 0
        self.done: str | None = None
        try:
            self.obs, _ = self.env.reset(seed=seed)
        except Exception:
            self.close()
            raise

    def step(self) -> dict[str, Any]:
        if self.done:
            raise RuntimeError("Start a new episode")
        action = np.asarray(self.policy(self.obs.copy()), dtype=np.float32)
        if not self.env.action_space.contains(action):
            raise ValueError("Invalid arm action")
        self.obs, reward, ended, limited, _ = self.env.step(action)
        self.tick += 1
        self.done = "terminated" if ended else "timeout" if limited else None
        t = self.tick * self.env.unwrapped.dt
        return dict(
            tick=self.tick,
            t=t,
            stamp_ns=round(t * 1e9),
            applied=action.tolist(),
            reward=float(reward),
            done=self.done,
        )

    def close(self) -> None:
        self.env.close()


def zero_policy(observation: np.ndarray) -> np.ndarray:
    return np.zeros(2)


def sample(seed: int) -> list[dict[str, Any]]:
    with closing(Reach(seed, zero_policy)) as run:
        return [run.step() for _ in range(3)]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=41)
    args = parser.parse_args()
    frames = sample(args.seed)
    if frames != sample(args.seed):
        raise RuntimeError("Repeated simulation diverged")
    print(json.dumps(frames, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()

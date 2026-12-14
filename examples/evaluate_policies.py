"""Compare the Studio controllers on paired reset seeds, without wall-clock pacing."""

import argparse
import json
import math
import platform
from pathlib import Path
from typing import Any

import gymnasium as gym
import mujoco
import numpy as np
from policies import DIGESTS
from worker import Body


def evaluate(name: str, seed: int, backend: str = "cpp") -> dict[str, Any]:
    episode = Body("humanoid", seed, {"policy": name, "effort": 0.3, "backend": backend})
    try:
        frames = [episode.step()]
        while not frames[-1]["done"]:
            frames.append(episode.step())
        f = frames[-1]
        out = dict(
            backend=backend,
            policy=name,
            seed=seed,
            steps=f["steps"],
            outcome=f["done"],
            reward=sum(g["reward"] for g in frames),
            forward_m=f["body"][0] - frames[0]["body"][0],
            ms_p95=float(np.percentile([g["ms"] for g in frames[1:]], 95)),
            actor_sha256=f.get("actor_sha256"),
            revision=f.get("revision"),
        )
        if name in DIGESTS:
            assert f["actor_sha256"] == DIGESTS[name] and f["steps"] <= 1000
            assert math.isclose(
                out["reward"], f["episode_return"], rel_tol=1e-12, abs_tol=1e-10
            ) and all(g["inference_ms"] > 0 for g in frames[1:])
            out["inference_ms_per_action"] = sum(g["inference_ms"] for g in frames) / f["steps"]
        return dict(summary=out, frames=frames)
    finally:
        episode.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--backend", choices=("cpp", "python"), default="cpp")
    parser.add_argument("--seeds", nargs="+", type=int, default=[0, 7, 33, 41, 42, 77])
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    runs = []
    for policy in ("passive", "ppo", "tqc"):
        for seed in args.seeds:
            result = evaluate(policy, seed, args.backend)
            runs.append(result["summary"])
            (args.output / f"{policy}-{seed}.json").write_text(json.dumps(result, allow_nan=False))
        rows = [r for r in runs if r["policy"] == policy]
        print(
            policy,
            [r["steps"] for r in rows],
            round(float(np.mean([r["reward"] for r in rows])), 2),
            flush=True,
        )
    manifest = dict(
        python=platform.python_version(),
        platform=platform.platform(),
        gymnasium=gym.__version__,
        mujoco=mujoco.__version__,
        numpy=np.__version__,
        runs=runs,
    )
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False))

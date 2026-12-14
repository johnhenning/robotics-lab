"""Compare closed-loop LIBERO policies on the same generated Spatial starts."""

import argparse
import hashlib
import json
import os
from contextlib import closing
from importlib.metadata import version
from time import perf_counter

import numpy as np
from policies import MODELS

os.environ["HF_HUB_OFFLINE"] = "1"
os.environ["TOKENIZERS_PARALLELISM"] = "false"


def observation_hash(obs: dict[str, np.ndarray]) -> str:
    digest = hashlib.sha256()
    for name in sorted(obs):
        digest.update(name.encode())
        digest.update(obs[name].tobytes())
    return digest.hexdigest()


def main() -> None:
    import torch
    from simulator import HZ, SCENE, Simulator

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", choices=MODELS, default="smolvla")
    parser.add_argument("--device", choices=("mps", "cpu", "cuda"), default="cpu")
    parser.add_argument("--seeds", "--seed", type=int, nargs="+", default=[41])
    parser.add_argument("--tasks", type=int, nargs="+", choices=range(10), default=list(range(10)))
    args = parser.parse_args()
    durations = []
    episodes = []
    spec = MODELS[args.model]
    start = perf_counter()
    policy = spec.load(args.seeds[0], args.device)
    load_seconds = perf_counter() - start
    identity = dict(
        model=args.model,
        revision=spec.revision,
        device=args.device,
        control_mode=spec.mode,
        horizon=policy.horizon,
    )
    for seed in args.seeds:
        for task in args.tasks:
            with closing(Simulator(task, seed, spec.mode)) as env:
                obs = env.reset()
                initial = observation_hash(obs)
                policy.reset(seed)
                num_chunks = 0
                start = perf_counter()
                while not env.done:
                    before = perf_counter()
                    actions = policy.chunk(obs, env.task)
                    durations.append((perf_counter() - before) * 1000)
                    num_chunks += 1
                    for action in actions:
                        obs = env.step(action)
                        if env.done:
                            break
                elapsed = perf_counter() - start
                result = dict(
                    **identity,
                    seed=seed,
                    task=task,
                    prompt=env.task,
                    initial=initial,
                    success=env.success,
                    steps=env.tick,
                    chunks=num_chunks,
                    seconds=elapsed,
                    hz=env.tick / elapsed,
                )
                print(json.dumps(result), flush=True)
                episodes.append(result)
    summary = dict(
        **identity,
        seeds=args.seeds,
        scene=SCENE,
        load_seconds=load_seconds,
        versions={name: version(name) for name in ("torch", "lerobot", "mujoco", "hf-libero")},
        successes=sum(e["success"] for e in episodes),
        trials=len(episodes),
        hz=sum(e["steps"] for e in episodes) / sum(e["seconds"] for e in episodes),
        median_ms=float(np.median(durations)),
        p95_ms=float(np.percentile(durations, 95)),
        budget_ms=policy.horizon * 1000 / HZ,
        chunks_late=sum(t > policy.horizon * 1000 / HZ for t in durations),
        chunks=len(durations),
    )
    if args.device == "cuda":
        summary.update(
            gpu=torch.cuda.get_device_name(),
            peak_allocated=torch.cuda.max_memory_allocated(),
            peak_reserved=torch.cuda.max_memory_reserved(),
        )
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()

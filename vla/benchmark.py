"""Reproduce one seeded closed-loop trial per LIBERO Spatial task. No prerecorded starts."""

import argparse
import json
import os
from contextlib import closing
from time import perf_counter

import numpy as np

os.environ["HF_HUB_OFFLINE"] = "1"


def main() -> None:
    from policy import Policy
    from prepare import REVISION
    from simulator import Simulator

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", choices=("mps", "cpu", "cuda"), default="cpu")
    parser.add_argument("--seed", type=int, default=41)
    parser.add_argument("--tasks", type=int, nargs="+", choices=range(10), default=list(range(10)))
    args = parser.parse_args()
    durations = []
    episodes = []
    p = Policy(args.seed, args.device)
    for task in args.tasks:
        with closing(Simulator(task, args.seed)) as env:
            obs = env.reset()
            p.reset(args.seed)
            num_chunks = 0
            start = perf_counter()
            while not env.done:
                before = perf_counter()
                actions = p.chunk(obs, env.task)
                durations.append((perf_counter() - before) * 1000)
                num_chunks += 1
                for action in actions:
                    obs = env.step(action)
                    if env.done:
                        break
            elapsed = perf_counter() - start
            result = dict(
                task=task,
                prompt=env.task,
                success=env.success,
                steps=env.tick,
                chunks=num_chunks,
                seconds=elapsed,
                hz=env.tick / elapsed,
            )
            print(json.dumps(result), flush=True)
            episodes.append(result)
    print(
        json.dumps(
            dict(
                device=args.device,
                seed=args.seed,
                revision=REVISION,
                successes=sum(e["success"] for e in episodes),
                trials=len(episodes),
                hz=sum(e["steps"] for e in episodes) / sum(e["seconds"] for e in episodes),
                median_ms=float(np.median(durations)),
                p95_ms=float(np.percentile(durations, 95)),
                chunks_late=sum(t > p.horizon * 50 for t in durations),
                chunks=len(durations),
            )
        ),
        flush=True,
    )


if __name__ == "__main__":
    main()

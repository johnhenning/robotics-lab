"""Measure complete Studio body episodes, excluding reset, pacing and network I/O."""

import argparse
import json
import platform
import time
from collections import defaultdict
from pathlib import Path
from statistics import fmean
from typing import Any

import gymnasium
import mujoco
import numpy as np
from policies import DIGESTS
from worker import Body

type Record = dict[str, Any]


def trial(
    mode: str, policy: str, backend: str, seed: int, effort: float, **conditions: float
) -> tuple[Record, list[float]]:
    episode = Body(mode, seed, dict(policy=policy, backend=backend, effort=effort, **conditions))
    times = []
    applied = 0.0
    path = []
    try:
        frame = episode.step()
        while not frame["done"]:
            start = time.perf_counter_ns()
            frame = episode.step()
            times.append((time.perf_counter_ns() - start) / 1e6)
            applied += frame["applied_y"]
            path.append(abs(frame["lateral_m"]))
        return dict(
            mode=mode,
            policy=policy,
            backend=backend,
            seed=seed,
            effort=effort,
            steps=frame["steps"],
            outcome=frame["done"],
            applied_y=applied,
            payload_kg=frame.get("payload_kg"),
            estimated_payload=frame.get("estimated_payload"),
            identified_payload=frame.get("identified_payload"),
            identified_offset_m=frame.get("identified_offset_m"),
            traction_mode=frame.get("traction_mode"),
            contact_ratio=frame.get("contact_ratio"),
            load_gain=frame.get("load_gain"),
            control_rms=frame["control_rms"],
            conditions=conditions,
            reward=frame["episode_return"],
            forward_m=frame["forward_m"],
            lateral_m=abs(frame["lateral_m"]),
            signed_lateral_m=frame["lateral_m"],
            mean_abs_y_m=fmean(path),
            peak_abs_y_m=max(path),
            actor_sha256=frame.get("actor_sha256"),
            first_step_ms=times[0],
            p95_ms=float(np.percentile(times, 95)),
        ), times
    finally:
        episode.close()


def summarize(rows: list[Record], t: list[float]) -> Record:
    mode, policy, backend, effort = (rows[0][k] for k in ("mode", "policy", "backend", "effort"))
    return dict(
        mode=mode,
        policy=policy,
        backend=backend,
        effort=effort,
        episodes=len(rows),
        falls=sum(r["outcome"] == "terminated" for r in rows),
        **{
            k: fmean(r[k] for r in rows)
            for k in (
                "steps",
                "reward",
                "forward_m",
                "lateral_m",
                "mean_abs_y_m",
                "peak_abs_y_m",
                "control_rms",
            )
        },
        frames=len(t),
        p50_ms=float(np.percentile(t, 50)),
        p95_ms=float(np.percentile(t, 95)),
        p99_ms=float(np.percentile(t, 99)),
        worker_fps=1000 / fmean(t),
        misses_30hz=sum(ms > 1000 / 30 for ms in t),
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--start", type=int, default=301)
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--effort", type=float, nargs="+", default=[0.3])
    parser.add_argument(
        "--backends", choices=("cpp", "python"), nargs="+", default=["cpp", "python"]
    )
    parser.add_argument(
        "--tasks",
        choices=("ant", "swimmer", "humanoid"),
        nargs="+",
        default=["ant", "swimmer"],
        help="Humanoid requires the selected verified local actors.",
    )
    parser.add_argument(
        "--humanoid-policies",
        choices=tuple(DIGESTS),
        nargs="+",
        default=["tqc", "ppo"],
        help="Select tqc tqc-ramp to pair the original and experimental policies.",
    )
    args = parser.parse_args()
    if args.count < 1 or args.start < 0 or args.output.exists():
        parser.error("Choose a fresh output, nonnegative start and positive count")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    results: list[Record] = []
    summaries: list[Record] = []
    for mode in args.tasks:
        policies = {
            "ant": ("wave", "gait", "heading", "stride"),
            "swimmer": ("wave", "gait"),
            "humanoid": args.humanoid_policies,
        }
        for policy in policies[mode]:
            for effort in [0.3] if mode == "humanoid" else args.effort:
                elapsed: dict[str, list[float]] = defaultdict(list)
                grouped: dict[str, list[Record]] = defaultdict(list)
                for seed in range(args.start, args.start + args.count):
                    for backend in args.backends if seed % 2 else reversed(args.backends):
                        row, times = trial(mode, policy, backend, seed, effort)
                        grouped[backend].append(row)
                        results.append(row)
                        elapsed[backend].extend(times)
                for backend, rows in grouped.items():
                    t = elapsed[backend]
                    summary = summarize(rows, t)
                    summaries.append(summary)
                    print(json.dumps(summary, allow_nan=False), flush=True)
    report = dict(
        python=platform.python_version(),
        platform=platform.platform(),
        gymnasium=gymnasium.__version__,
        mujoco=mujoco.__version__,
        numpy=np.__version__,
        summaries=summaries,
        runs=results,
    )
    with args.output.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)


if __name__ == "__main__":
    main()

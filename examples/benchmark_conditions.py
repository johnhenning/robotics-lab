"""Run matched Ant and Humanoid episodes under repeatable physics changes."""

import argparse
import json
import platform
from pathlib import Path
from statistics import fmean

import gymnasium
import mujoco
import numpy as np
from benchmark_bodies import Record, summarize, trial

POLICIES = {
    "ant": ("heading", "stride"),
    "humanoid": ("tqc-ramp", "tqc-soft", "tqc-ballast", "tqc-mirror"),
}
COMMON: dict[str, dict[str, float]] = {
    "stock": {},
    "slick": {"friction": 0.4},
    "grip": {"friction": 1.3},
    "light": {"payload": 0.02},
    "medium": {"payload": 0.05},
    "heavy": {"payload": 0.1},
    "combined": {"friction": 0.4, "payload": 0.1},
}
BALANCE = {
    "push-left": {"impulse_y": 15.0},
    "push-right": {"impulse_y": -15.0},
    "wide-reset": {"reset_noise": 0.04},
}


def matched(rows: list[Record], baseline: list[Record]) -> Record:
    """Separate survival from tracking accuracy on jointly completed seeds."""
    pairs = list(zip(rows, baseline, strict=True))
    assert all(a["seed"] == b["seed"] for a, b in pairs)
    both = [(a, b) for a, b in pairs if a["outcome"] == b["outcome"] == "timeout"]
    return dict(
        baseline=baseline[0]["policy"],
        saved=sum(a["outcome"] == "timeout" != b["outcome"] for a, b in pairs),
        lost=sum(b["outcome"] == "timeout" != a["outcome"] for a, b in pairs),
        both_finished=len(both),
        drift_delta_m=fmean(a["lateral_m"] - b["lateral_m"] for a, b in both) if both else None,
        forward_delta_m=fmean(a["forward_m"] - b["forward_m"] for a, b in both) if both else None,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--start", type=int, default=8001)
    parser.add_argument("--count", type=int, default=32)
    parser.add_argument("--backend", choices=["cpp", "python"], default="cpp")
    parser.add_argument("--tasks", choices=POLICIES, nargs="+", default=["ant"])
    parser.add_argument(
        "--humanoid-policies",
        choices=POLICIES["humanoid"],
        nargs="+",
        help="Use the first policy as the paired baseline",
        default=POLICIES["humanoid"],
    )
    parser.add_argument("--cases", choices=COMMON | BALANCE, nargs="+")
    parser.add_argument("--ant-effort", type=float, default=0.6)
    args = parser.parse_args()
    if args.start < 0 or args.count < 1 or args.output.exists() or not 0 <= args.ant_effort <= 1:
        parser.error("Use a fresh file, valid seeds, positive count and effort in [0,1]")
    if args.cases and "humanoid" not in args.tasks and set(args.cases).intersection(BALANCE):
        parser.error("Push and wide-reset trials require Humanoid")
    for names in (args.tasks, args.humanoid_policies, args.cases or []):
        if len(set(names)) != len(names):
            parser.error("Repeated tasks, policies or conditions would duplicate seeds")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    results = []
    summaries = []
    for mode in args.tasks:
        policies = args.humanoid_policies if mode == "humanoid" else POLICIES[mode]
        effort = args.ant_effort if mode == "ant" else 0.3
        cases = COMMON if mode == "ant" else COMMON | BALANCE
        for case, conditions in cases.items():
            if args.cases and case not in args.cases:
                continue
            grouped: dict[str, list[Record]] = {p: [] for p in policies}
            elapsed: dict[str, list[float]] = {p: [] for p in policies}
            for seed in range(args.start, args.start + args.count):
                offset = seed % len(policies)
                for policy in policies[offset:] + policies[:offset]:
                    row, times = trial(mode, policy, args.backend, seed, effort, **conditions)
                    row["case"] = case
                    results.append(row)
                    grouped[policy].append(row)
                    elapsed[policy].extend(times)
            for policy, rows in grouped.items():
                summary = dict(
                    case=case,
                    **summarize(rows, elapsed[policy]),
                    pushes_delivered=sum(r["applied_y"] != 0 for r in rows),
                    **matched(rows, grouped[policies[0]]),
                )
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

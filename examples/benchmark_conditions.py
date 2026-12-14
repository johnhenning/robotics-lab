"""Run matched Ant and Humanoid episodes under repeatable physics changes."""

import argparse
import json
import os
import platform
from pathlib import Path
from statistics import fmean

import gymnasium
import mujoco
import numpy as np
from benchmark_bodies import Record, summarize, trial

POLICIES = {
    "ant": ("heading", "stride", "sprint", "traction"),
    "humanoid": (
        "tqc-ramp",
        "tqc-soft",
        "tqc-ballast",
        "tqc-mirror",
        "tqc-track",
        "tqc-load",
        "tqc-identify",
    ),
}
COMMON: dict[str, dict[str, float]] = {
    "stock": {},
    "slick": {"friction": 0.4},
    "grip": {"friction": 1.3},
    "grip-loaded": {"friction": 1.3, "payload": 0.1},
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
EXTRA_LOAD = {
    "ballast-125": {"payload": 0.125},
    "ballast-1375": {"payload": 0.1375},
    "ballast-150": {"payload": 0.15},
    "slick-125": {"payload": 0.125, "friction": 0.4},
    "slick-1375": {"payload": 0.1375, "friction": 0.4},
    "slick-150": {"payload": 0.15, "friction": 0.4},
    "front-100": {"payload": 0.1, "payload_offset_m": 0.05},
    "rear-100": {"payload": 0.1, "payload_offset_m": -0.05},
    "front-150": {"payload": 0.15, "payload_offset_m": 0.05},
    "rear-150": {"payload": 0.15, "payload_offset_m": -0.05},
}
SURFACES = {
    "ice": {"friction": 0.3},
    "ice-loaded": {"friction": 0.3, "payload": 0.1},
    "damp": {"friction": 0.5},
    "damp-loaded": {"friction": 0.5, "payload": 0.1},
}


def push_step(seed: int, first: int, last: int) -> int:
    """Use the same 1-based impulse time for every policy and both directions."""
    return int(np.random.default_rng([seed, 18]).integers(first, last, endpoint=True))


def matched(rows: list[Record], baseline: list[Record]) -> Record:
    """Separate survival from tracking accuracy on jointly completed seeds."""
    pairs = list(zip(rows, baseline, strict=True))
    assert all(a["seed"] == b["seed"] for a, b in pairs)
    assert all(a["conditions"] == b["conditions"] for a, b in pairs)
    both = [(a, b) for a, b in pairs if a["outcome"] == b["outcome"] == "timeout"]
    return dict(
        baseline=baseline[0]["policy"],
        saved=sum(a["outcome"] == "timeout" != b["outcome"] for a, b in pairs),
        lost=sum(b["outcome"] == "timeout" != a["outcome"] for a, b in pairs),
        both_finished=len(both),
        mean_abs_y_delta_m=fmean(a["mean_abs_y_m"] - b["mean_abs_y_m"] for a, b in both)
        if both
        else None,
        peak_abs_y_delta_m=fmean(a["peak_abs_y_m"] - b["peak_abs_y_m"] for a, b in both)
        if both
        else None,
        drift_delta_m=fmean(a["lateral_m"] - b["lateral_m"] for a, b in both) if both else None,
        forward_delta_m=fmean(a["forward_m"] - b["forward_m"] for a, b in both) if both else None,
    )


def diagnostics(rows: list[Record]) -> Record:
    """Report tail risks over all starts and fit errors where an estimate exists."""
    drift = [r["lateral_m"] for r in rows]
    result = dict(
        final_drift_p95_m=float(np.percentile(drift, 95)),
        final_drift_max_m=max(drift),
        final_drift_over_2m=sum(y > 2 for y in drift),
    )
    if rows[0]["policy"] == "traction":
        result["gaits"] = {
            gait: sum(r["traction_mode"] == gait for r in rows)
            for gait in ("sampling", "low", "blend", "sprint")
        }
    if rows[0]["policy"] in ("tqc-load", "tqc-identify"):
        for field, truth, scale, unit in (
            ("estimated_payload", "payload", 100, "pp"),
            ("identified_payload", "payload", 100, "pp"),
            ("identified_offset_m", "payload_offset_m", 1000, "mm"),
        ):
            errors = [
                scale * abs(r[field] - r["conditions"].get(truth, 0.0))
                for r in rows
                if r.get(field) is not None
                and (unit != "mm" or r["conditions"].get("payload", 0.0) > 0)
            ]
            result[f"{field}_count"] = len(errors)
            result[f"{field}_mae_{unit}"] = fmean(errors) if errors else None
    return result


def main() -> None:
    parser = argparse.ArgumentParser(prog=os.environ.get("ROBOLAB_CLI_PROG"), description=__doc__)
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
        default=POLICIES["humanoid"][:-1],
    )
    parser.add_argument(
        "--ant-policies",
        choices=POLICIES["ant"],
        nargs="+",
        default=["heading", "stride"],
        help="First policy is the baseline",
    )
    parser.add_argument(
        "--push-window",
        type=int,
        nargs=2,
        metavar=("FIRST", "LAST"),
        help="Sample an inclusive 1-based Humanoid step for each seed (default 40 40)",
    )
    parser.add_argument("--cases", choices=COMMON | BALANCE | EXTRA_LOAD | SURFACES, nargs="+")
    parser.add_argument("--ant-effort", type=float, default=0.6)
    args = parser.parse_args()
    if args.start < 0 or args.count < 1 or args.output.exists() or not 0 <= args.ant_effort <= 1:
        parser.error("Use a fresh file, valid seeds, positive count and effort in [0,1]")
    if (
        args.cases
        and "humanoid" not in args.tasks
        and set(args.cases).intersection(BALANCE | EXTRA_LOAD)
    ):
        parser.error("Selected trials require Humanoid")
    if args.push_window is not None and (
        "humanoid" not in args.tasks
        or not 1 <= args.push_window[0] <= args.push_window[1] <= 1000
        or (args.cases and not {"push-left", "push-right"}.intersection(args.cases))
    ):
        parser.error("Select Humanoid push trials and steps between 1 and 1000 in order")
    window = args.push_window or [40, 40]
    for names in (args.tasks, args.humanoid_policies, args.ant_policies, args.cases or []):
        if len(set(names)) != len(names):
            parser.error("Repeated tasks, policies or conditions would duplicate seeds")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    results = []
    summaries = []
    for mode in args.tasks:
        policies = args.humanoid_policies if mode == "humanoid" else args.ant_policies
        effort = args.ant_effort if mode == "ant" else 0.3
        cases = COMMON if mode == "ant" else COMMON | BALANCE
        if args.cases:
            cases = cases | SURFACES
        if args.cases and mode == "humanoid":
            cases = cases | EXTRA_LOAD
        for case, conditions in cases.items():
            if (not args.cases and case == "grip-loaded") or (
                args.cases and case not in args.cases
            ):
                continue
            grouped: dict[str, list[Record]] = {p: [] for p in policies}
            elapsed: dict[str, list[float]] = {p: [] for p in policies}
            for seed in range(args.start, args.start + args.count):
                configured = conditions.copy()
                if "impulse_y" in conditions:
                    configured["impulse_step"] = push_step(seed, *window)
                offset = seed % len(policies)
                for policy in policies[offset:] + policies[:offset]:
                    row, times = trial(mode, policy, args.backend, seed, effort, **configured)
                    row["case"] = case
                    results.append(row)
                    grouped[policy].append(row)
                    elapsed[policy].extend(times)
            for policy, rows in grouped.items():
                summary = dict(
                    case=case,
                    **summarize(rows, elapsed[policy]),
                    pushes_delivered=sum(r["applied_y"] != 0 for r in rows),
                    **diagnostics(rows),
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
        push_window=window if "humanoid" in args.tasks else None,
        summaries=summaries,
        runs=results,
    )
    with args.output.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)


if __name__ == "__main__":
    main()

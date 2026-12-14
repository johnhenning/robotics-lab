"""Run a paired matrix of seeded, synthetic traffic encounters without rendering."""

import argparse
import json
import math
from collections import Counter
from contextlib import closing
from itertools import product
from pathlib import Path
from statistics import fmean
from time import perf_counter
from typing import Any

from driving import DENSITIES, HZ, LIMIT, PROFILES, SCENARIOS, Driving


def measure(
    mode: str, seed: int, profile: str, traffic: str, timings: list[float]
) -> dict[str, Any]:
    options = dict(profile=profile, traffic=traffic)
    decisions: Counter[str] = Counter()
    max_brake = 0.0
    margin = math.inf
    with closing(Driving(mode, seed, options)) as run:
        for tick in range(LIMIT + 1):
            frame = run.step()
            if tick != frame["tick"]:
                raise RuntimeError("Driving timeline is discontinuous")
            road = frame["road"]
            margin = min(margin, frame["clearance"])
            if tick:
                timings.append(frame["ms"])
            if frame["done"]:
                break
            decisions[frame["decision"]] += 1
            max_brake = max(max_brake, -road["accel"])
        else:
            raise RuntimeError("Driving episode did not terminate")
    return dict(
        mode=mode,
        seed=seed,
        **options,
        outcome=frame["done"],
        ticks=tick,
        seconds=frame["t"],
        min_gap_m=margin,
        peak_brake_mps2=max_brake,
        decisions=decisions,
    )


def benchmark(
    modes: list[str], seeds: list[int], profiles: list[str], densities: list[str]
) -> dict[str, Any]:
    timings: list[float] = []
    runs = []
    start = perf_counter()
    for mode, seed, profile, density in product(modes, seeds, profiles, densities):
        runs.append(measure(mode, seed, profile, density, timings))
    elapsed = perf_counter() - start
    timings.sort()
    summary = {}
    for mode in modes:
        batch = [r for r in runs if r["mode"] == mode]
        summary[mode] = dict(
            outcomes=Counter(r["outcome"] for r in batch),
            mean_seconds=fmean(r["seconds"] for r in batch),
            min_gap_m=min(r["min_gap_m"] for r in batch),
            peak_brake_mps2=max(r["peak_brake_mps2"] for r in batch),
        )
    timing = {f"p{p}_ms": timings[math.ceil(len(timings) * p / 100) - 1] for p in (50, 95, 99)}
    timing.update(
        steps=len(timings),
        over_budget=sum(ms >= 1000 / HZ for ms in timings),
        wall_seconds=elapsed,
        steps_per_second=len(timings) / elapsed,
    )
    return dict(
        backend="cpp",
        hz=HZ,
        scope="Unpaced worker plus snapshot conversion. No renderer, network or scheduler.",
        summary=summary,
        timing=timing,
        runs=runs,
    )


def main() -> None:
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--modes", choices=SCENARIOS, nargs="+", default=list(SCENARIOS))
    cli.add_argument("--profiles", choices=PROFILES, nargs="+", default=list(PROFILES))
    cli.add_argument("--traffic", choices=DENSITIES, nargs="+", default=list(DENSITIES))
    cli.add_argument("--seeds", type=int, nargs="+", default=[41, 42, 43, 44])
    cli.add_argument("--output", type=Path)
    args = cli.parse_args()
    results = benchmark(args.modes, args.seeds, args.profiles, args.traffic)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(results, allow_nan=False, indent=2) + "\n")
    print(json.dumps({k: v for k, v in results.items() if k != "runs"}, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()

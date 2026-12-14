"""Run a paired matrix of seeded, synthetic traffic encounters without rendering."""

import argparse
import json
import math
import os
from collections import Counter
from collections.abc import Sequence
from contextlib import closing
from itertools import product
from pathlib import Path
from statistics import fmean
from time import perf_counter
from typing import Any, NamedTuple

from driving import DENSITIES, HZ, LIMIT, PROFILES, SCENARIOS, SENSING, Driving

type Record = dict[str, Any]
MATCH_M = {"person": 0.8, "car": 2.0, "truck": 2.0}


class Sample(NamedTuple):
    """Keep only scoring inputs, never the camera or LiDAR buffers."""

    pose: Sequence[float]
    tracks: list[Record]
    ego: Record
    actors: list[Record]


def match(sample: Sample) -> list[tuple[int, str]]:
    """Greedy one-to-one association at forecast issue time, before seeing the future."""
    candidates = []
    for i, track in enumerate(sample.tracks):
        for actor in sample.actors:
            if track["kind"] != actor["kind"]:
                continue
            distance = math.hypot(track["x"] - actor["x"], track["y"] - actor["y"])
            if distance <= MATCH_M[track["kind"]]:
                candidates.append((distance, i, actor["id"]))
    used: set[str] = set()
    pairs: dict[int, str] = {}
    for _, i, actor_id in sorted(candidates):
        if i not in pairs and actor_id not in used:
            pairs[i] = actor_id
            used.add(actor_id)
    return list(pairs.items())


def score(history: list[Sample]) -> Record:
    """Evaluate once the episode has closed. Oracle has no estimated samples."""
    squared_error = [(s.pose[0] - s.ego["x"]) ** 2 + (s.pose[1] - s.ego["y"]) ** 2 for s in history]
    distances: list[float] = []
    tracks = actors = 0
    for current, later in zip(history, history[HZ:], strict=False):
        pairs = match(current)
        future = {a["id"]: a for a in later.actors}
        tracks += len(current.tracks)
        actors += sum(a["id"] in future for a in current.actors)
        for i, actor_id in pairs:
            if actor_id in future:
                # The worker exports 0.5, 1 and 2 second forecasts in map coordinates.
                x, y = current.tracks[i]["future"][1]
                a = future[actor_id]
                distances.append(math.hypot(x - a["x"], y - a["y"]))
    return dict(
        localization_samples=len(history),
        localization_rmse_m=math.sqrt(fmean(squared_error)) if squared_error else None,
        forecast_1s_tracks=tracks,
        forecast_1s_actors=actors,
        forecast_1s_matches=len(distances),
        forecast_1s_fde_m=fmean(distances) if distances else None,
    )


def measure(
    mode: str, seed: int, profile: str, traffic: str, timings: list[float], sensing: str = "fusion"
) -> Record:
    options = dict(profile=profile, traffic=traffic, sensing=sensing)
    history: list[Sample] = []
    decisions: Counter[str] = Counter()
    max_brake = 0.0
    margin = math.inf
    with closing(Driving(mode, seed, options)) as run:
        for tick in range(LIMIT + 1):
            frame = run.step()
            if tick != frame["tick"]:
                raise RuntimeError("Driving timeline is discontinuous")
            road = frame["road"]
            if road["sensing"] != sensing:
                raise RuntimeError("Driving sensor mode was not applied")
            if sensing != "oracle":
                sensor = road["sensor"]
                history.append(
                    Sample(sensor["pose"], sensor["tracks"], road["ego"], road["actors"])
                )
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
        layout=road["layout"],
        **score(history),
        outcome=frame["done"],
        ticks=tick,
        seconds=frame["t"],
        min_gap_m=margin,
        peak_brake_mps2=max_brake,
        decisions=decisions,
    )


def summarize(batch: list[Record]) -> Record:
    """Pool residuals by sample count, keeping coverage next to conditional error."""
    n = sum(r["localization_samples"] for r in batch)
    matches = sum(r["forecast_1s_matches"] for r in batch)
    squared_error = math.fsum(
        r["localization_samples"] * r["localization_rmse_m"] ** 2
        for r in batch
        if r["localization_samples"]
    )
    displacement = math.fsum(
        r["forecast_1s_matches"] * r["forecast_1s_fde_m"] for r in batch if r["forecast_1s_matches"]
    )
    return dict(
        outcomes=Counter(r["outcome"] for r in batch),
        mean_seconds=fmean(r["seconds"] for r in batch),
        min_gap_m=min(r["min_gap_m"] for r in batch),
        peak_brake_mps2=max(r["peak_brake_mps2"] for r in batch),
        localization_samples=n,
        localization_rmse_m=math.sqrt(squared_error / n) if n else None,
        forecast_1s_tracks=sum(r["forecast_1s_tracks"] for r in batch),
        forecast_1s_actors=sum(r["forecast_1s_actors"] for r in batch),
        forecast_1s_matches=matches,
        forecast_1s_fde_m=displacement / matches if matches else None,
    )


def benchmark(
    modes: list[str],
    seeds: list[int],
    profiles: list[str],
    densities: list[str],
    sensing: Sequence[str] = ("fusion",),
) -> Record:
    timings: list[float] = []
    runs = []
    start = perf_counter()
    for mode, seed, profile, density, inputs in product(modes, seeds, profiles, densities, sensing):
        runs.append(measure(mode, seed, profile, density, timings, inputs))
    elapsed = perf_counter() - start
    timings.sort()
    summary = {}
    for mode in modes:
        batch = [r for r in runs if r["mode"] == mode]
        summary[mode] = summarize(batch)
        if len(sensing) > 1:
            summary[mode]["by_sensing"] = {
                key: summarize([r for r in batch if r["sensing"] == key]) for key in sensing
            }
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
        sensing=list(sensing),
        scope="Unpaced worker and snapshot conversion. Only wall time and throughput include "
        "offline scoring. No renderer, network or scheduler.",
        scoring=dict(
            localization="XY RMSE over estimated poses, including initial and terminal samples.",
            forecast="Mean 1 s endpoint error conditional on a greedy nearest one-to-one "
            "same-class match at issue time. Truth IDs are held fixed for scoring. Counts "
            "include all tracks with a complete horizon and all actors present at both ticks, "
            "even occluded. Each tick counts separately.",
            match_radius_m=MATCH_M,
            unavailable="Null for missing estimates or no matched forecasts. Oracle has no estimates.",
        ),
        summary=summary,
        timing=timing,
        runs=runs,
    )


def main() -> None:
    cli = argparse.ArgumentParser(prog=os.environ.get("ROBOLAB_CLI_PROG"), description=__doc__)
    cli.add_argument("--modes", choices=SCENARIOS, nargs="+", default=list(SCENARIOS))
    cli.add_argument("--profiles", choices=PROFILES, nargs="+", default=list(PROFILES))
    cli.add_argument("--traffic", choices=DENSITIES, nargs="+", default=list(DENSITIES))
    cli.add_argument(
        "--sensing",
        choices=SENSING,
        nargs="+",
        default=["fusion"],
        help="One or more sensor settings to compare at every seed (default: fusion).",
    )
    cli.add_argument("--seeds", type=int, nargs="+", default=[41, 42, 43, 44])
    cli.add_argument("--output", type=Path)
    args = cli.parse_args()
    results = benchmark(args.modes, args.seeds, args.profiles, args.traffic, args.sensing)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(results, allow_nan=False, indent=2) + "\n")
    print(json.dumps({k: v for k, v in results.items() if k != "runs"}, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()

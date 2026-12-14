"""Paired unpaced MuJoCo stress cases. Run in the navigation environment.

Use --backend both to emit one JSON line per case with paired metrics. Regime
changes are fixed by tick, independent of the cart's true state. Physics truth
enters only scoring. Coverage uses nominal 95% chi-square upper bounds for
two pose dimensions and one scalar wall innovation. These dependent, gated
samples describe calibration on this fixture, not independent confidence tests.
Contacts and timeouts are reported, not filtered out or treated as successes.
"""

import argparse
import json
from collections import Counter
from dataclasses import asdict, dataclass
from math import dist, hypot, isclose, isfinite, sqrt
from statistics import fmean
from typing import Any

from navigation import Episode, trial

type Frame = dict[str, Any]


@dataclass(frozen=True)
class Case:
    seed: int
    noise: float = 0.03
    dropout: float = 0.25
    delay: int = 3
    obstacle: str = "seeded"
    belief: str = "gaussian"
    edits: tuple[tuple[int, str], ...] = ()


CASES = {
    "nominal": Case(41, 0.006, 0.0, 0, "scenario"),
    "delay-loss": Case(503, 0.006),
    "combined": Case(503),
    "combined-robust": Case(503, belief="robust"),
    "noisy": Case(925),
    "noisy-robust": Case(925, belief="robust"),
    "sparse": Case(932, 0.04, 0.4),
    "rearranged": Case(1202, obstacle="south", edits=((80, "center"),)),
    "rearranged-robust": Case(1202, obstacle="south", belief="robust", edits=((80, "center"),)),
    "cleared": Case(1202, obstacle="south", edits=((80, "center"), (150, "clear"))),
    "blind": Case(41, dropout=1.0, obstacle="scenario"),
}


def simulate(case: Case, backend: str) -> list[Frame]:
    options = asdict(case)
    edits = dict(options.pop("edits"))
    options.update(
        mode="crossing",
        safety="supervised",
        reasoning="agent",
        pass_memory=True,
        calibrated_segmenter=True,
        backend=backend,
    )
    if not edits:
        return trial(**options, paced=False, guidance="interactive")["frames"]

    episode = Episode(**options)
    frames = []
    try:
        episode.agent.guidance = "interactive"
        while not frames or not frames[-1]["done"]:
            if len(frames) in edits:
                episode.intervene(edits[len(frames)])
            frames.append(episode.step())
    finally:
        episode.close()
    return frames


def score(case: Case, frames: list[Frame], backend: str) -> dict[str, Any]:
    innovations = []
    errors = []
    resumed: dict[str, int | None] = {str(tick): None for tick, _ in case.edits}
    localized = 0
    for tick, f in enumerate(frames):
        audit = f["safety"]
        assert f["warehouse_methods"]["backend"] == backend
        speed = hypot(*f["applied"])
        assert tick == f["tick"] and audit["mode"] == "supervised"
        assert isclose(speed, audit["target_mps"], abs_tol=1e-12)
        assert speed <= audit["requested_mps"] + 1e-12
        event = f["agent"]
        assert event["action"] in event["options"] and event["tick"] == tick
        for edit_tick, command in case.edits:
            if tick == edit_tick:
                assert f["intervention"] == command and audit["reason"] == "scene-edit"
            if edit_tick <= tick <= edit_tick + case.delay:
                assert speed == 0
            if tick > edit_tick and speed and resumed[str(edit_tick)] is None:
                resumed[str(edit_tick)] = tick - edit_tick

        # Independent 2x2 Mahalanobis score against the synchronized reference.
        (a, b), (c, d) = f["cov"]
        det = a * d - b * c
        assert a > 0 and det > 0 and isclose(b, c, abs_tol=1e-12)
        x, y = (u - v for u, v in zip(f["ego"], f["cart"], strict=True))
        nees = (d * x * x - (b + c) * x * y + a * y * y) / det
        assert isfinite(nees) and nees >= 0 and isclose(nees, f["nees"], abs_tol=1e-10)
        errors.append(nees)
        update = f["belief_update"]
        assert 0 <= update["fixes"] == len(update["nis"]) <= 2
        assert all(isfinite(v) and v >= 0 for v in update["nis"])
        innovations.extend(update["nis"])
        assert isclose(f["sigma"], 2 * sqrt(a + d))
        assert update["localized"] == event["evidence"]["localized"]
        assert isclose(update["planner_margin"], f["sigma"])
        assert update["localized"] == (f["sigma"] < 0.2)
        localized += update["localized"]
        if case.dropout == 1:
            assert not f["scan"] and not update["fixes"]
            assert speed == hypot(*f["action"]) == 0

    final = frames[-1]
    if case.dropout == 1:
        assert final["done"] == "timeout"
    return dict(
        outcome=final["done"],
        frames=len(frames),
        pose_rmse_m=sqrt(fmean(f["error"] ** 2 for f in frames)),
        goal_error_m=dist(final["cart"], final["goal"]),
        min_clearance_m=min(f["clearance"] for f in frames),
        decisions=dict(Counter(f["decision"] for f in frames)),
        actions=dict(Counter(f["agent"]["action"] for f in frames)),
        safety=dict(Counter(f["safety"]["reason"] for f in frames)),
        ticks_to_resume=resumed,
        localized_ticks=localized,
        mean_nees=fmean(errors),
        nees_coverage95=fmean(v <= 5.991464547 for v in errors),
        fixes=len(innovations),
        mean_nis=fmean(innovations) if innovations else None,
        nis_coverage95=fmean(v <= 3.841458821 for v in innovations) if innovations else None,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("cpp", "python", "both"), default="cpp")
    parser.add_argument("--cases", nargs="+", choices=CASES, default=list(CASES))
    args = parser.parse_args()
    backends = ("python", "cpp") if args.backend == "both" else (args.backend,)
    for name in args.cases:
        case = CASES[name]
        metrics = {backend: score(case, simulate(case, backend), backend) for backend in backends}
        row = dict(case=name, config=asdict(case), metrics=metrics)
        print(json.dumps(row, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()

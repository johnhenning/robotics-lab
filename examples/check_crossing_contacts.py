"""Replay ten selected simulated contact cases from check_stress with four configurations."""

import argparse
import json
from collections import Counter
from itertools import product
from math import dist, hypot

from navigation import trial
from robotics_sim.crossing import ACTOR_RADIUS, RADIUS


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=("cpp", "python"), default="cpp")
    args = parser.parse_args()
    cases = [(925, False), (932, False), (503, True), (925, True), (932, True)]
    for safety, perception in product(("legacy", "supervised"), ("standard", "calibrated")):
        rows = []
        for (seed, combined), memory in product(cases, (False, True)):
            run = trial(
                "crossing",
                seed,
                False,
                obstacle="seeded",
                pass_memory=memory,
                guidance="interactive",
                noise=0.03,
                delay=3 if combined else 0,
                dropout=0.25 if combined else 0,
                safety=safety,
                perception=perception,
                backend=args.backend,
            )
            frames = run["frames"]
            # Use the simulator only to evaluate the completed trace.
            actor_gap = min(dist(f["cart"], f["actor"]) for f in frames) - RADIUS - ACTOR_RADIUS
            rows.append(
                dict(
                    seed=seed,
                    combined=combined,
                    pass_memory=memory,
                    outcome=run["summary"]["outcome"],
                    last_tick=frames[-1]["tick"],
                    closest_actor_m=actor_gap,
                    stopped_in_last_12=sum(hypot(*f["applied"]) == 0 for f in frames[-12:]),
                )
            )
        summary = Counter(r["outcome"] for r in rows)
        report = dict(
            backend=args.backend, safety=safety, perception=perception, outcomes=summary, cases=rows
        )
        print(json.dumps(report, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()

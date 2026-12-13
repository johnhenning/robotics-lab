"""Schedule simulated scans and decisions. Never sends a command."""

import argparse
import csv
from pathlib import Path
from time import perf_counter_ns

from control_lab import proportional
from motion_planning_lab import blocked
from perception_lab import clearance
from prediction_lab import forecast
from reasoning_lab import decide
from robotics_bench.timing import summarize
from robotics_core import Stamp
from robotics_runtime import Task, run
from robotics_sim import corridor
from robotics_viz import record


def scenario(changed: bool, output: Path, policy: str) -> None:
    # Load the simulator and issue a disposable scan before starting either lane.
    # All measured scans still execute the ray queries in their callback.
    start = perf_counter_ns()
    next(corridor(changed=changed, count=2))
    print("warm-up ms", (perf_counter_ns() - start) / 1e6)
    scans = iter(corridor(changed=changed))
    history = []
    decisions = []

    # Use logical simulation time for freshness and the native steady clock
    # for actual dispatch measurements. Do not feed measured delays into physics.
    def scan(i: int) -> None:
        t, origin, hits = next(scans)
        ns = i * 33_333_333
        assert abs(t - ns / 1e9) < 1e-6
        distance = clearance(((float(x), float(y)) for x, y, _ in hits - origin), 0.4)
        history.append((Stamp("sensor", "sim", ns, ns), float(origin[0]), distance, hits))

    def tick(i: int) -> None:
        now = i * 10_000_000
        sample = next((s for s in reversed(history) if s[0].usable(now, "sim", 50_000_000)), None)
        if sample is None:
            decisions.append((now, "observe", 0.0))
            return
        _, x, gap, _ = sample
        # Project the scripted sensor speed, with a static world, through one tick.
        future, _ = forecast((x, 0.0), (4.0 * 30 / 59, 0.0), 0.01)
        decision = decide(localized=True, blocked=blocked(gap, 6.0 - x, 0.2))
        requested = proportional(6.0 - future, 0.5, 1.0) if decision == "continue" else 0.0
        decisions.append((now, decision, requested))

    events = run(
        [
            Task(33_333_333, 60, scan, budget_ns=15_000_000, priority=1),
            Task(10_000_000, 200, tick, budget_ns=3_000_000, priority=2),
        ],
        policy=policy,
    )
    label = "changed" if changed else "original"
    if len(history) != 60 or len(decisions) != 200:
        raise RuntimeError("Missing updates")
    expected = "replan" if changed else "continue"
    if expected not in {d for _, d, _ in decisions} or any(
        d not in (expected, "observe") for _, d, _ in decisions
    ):
        raise RuntimeError("Unexpected decision")
    with (output / f"{label}.csv").open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(events[0]._fields)
        writer.writerows(events)
    for task in (0, 1):
        group = [e for e in events if e.task == task]
        score = summarize(
            (e.release_ns * 1e-9, e.start_ns * 1e-9, e.finish_ns * 1e-9) for e in group
        )
        print(
            label,
            task,
            len(group),
            "missed including last",
            sum(e.missed for e in group),
            "budget overruns",
            sum(e.overrun for e in group),
            "p95 ms",
            score["ready_p95_ms"],
        )
    # File IO and visualization stay outside the measured lane.
    with record(output / f"{label}.rrd") as log:
        for stamp, _, _, hits in history:
            log.time(stamp.acquired_ns / 1e9)
            log.points("scan", hits, (230, 130, 50))
        for now, decision, speed in decisions:
            log.time(now / 1e9)
            log.scalar("replan", float(decision == "replan"))
            log.scalar("requested_speed", speed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--policy", choices=["edf", "fixed"], default="edf")
    args = parser.parse_args()
    args.output.mkdir(parents=True)
    for changed in (False, True):
        scenario(changed, args.output, args.policy)

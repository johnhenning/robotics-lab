"""Compare two scripted scans without sending any hardware commands."""

from pathlib import Path

from control_lab import proportional
from motion_planning_lab import blocked
from perception_lab import clearance
from prediction_lab import forecast
from reasoning_lab import decide
from robotics_bench import deadlines
from robotics_core import Stamp
from robotics_sim import corridor
from robotics_viz import record

from robotics_lab import timeline


def main() -> None:
    with record(Path("reports/corridor.rrd")) as log:
        for changed in (False, True):
            label = "changed" if changed else "original"
            times = []
            decisions = []
            for t, origin, hits in corridor(changed=changed):
                times.append(t)
                ns = round(t * 1e9)
                stamp = Stamp("sensor", "simulation", ns, ns)
                points = ((float(x), float(y)) for x, y, _ in hits - origin)
                gap = clearance(points, 0.4)
                decision = decide(
                    localized=stamp.usable(ns, "simulation", 0),
                    blocked=blocked(gap, 6.0 - float(origin[0]), 0.2),
                )
                decisions.append(decision)
                log.time(t)
                log.points(label + "/scan", hits, (230, 130, 50) if changed else (70, 130, 235))
                log.scalar(label + "/replan", float(decision == "replan"))
            expected = "replan" if changed else "continue"
            if not all(d == expected for d in decisions):
                raise RuntimeError("Unexpected route decision")
            print(label, timeline(times), expected)
    # Independent fixture checks. No control feedback or measured timing here.
    assert forecast((0.0, 1.0), (0.0, -1.0), 1.0) == (0.0, 0.0)
    assert proportional(2.0, 1.0, 0.5) == 0.5
    assert deadlines([20.0, None], 33.0)["late"] == 1


if __name__ == "__main__":
    main()

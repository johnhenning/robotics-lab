"""Run 33 paired, unpaced warehouse trials. Stress outcomes and latency are descriptive."""

import json
from math import hypot, isclose
from typing import Any

from navigation import trial

WORKFLOWS = (("legacy", "baseline"), ("supervised", "baseline"), ("supervised", "agent"))
# Mode, seed, obstacle layout, ray dropout probability and command delay in ticks.
CASES = (
    ("crossing", 503, "seeded", 0.0, 0),
    ("crossing", 41, "seeded", 0.0, 0),
    ("crossing", 41, "scenario", 0.0, 0),
    ("changed", 41, "scenario", 0.0, 0),
    ("original", 41, "scenario", 0.0, 0),
    ("traffic", 41, "scenario", 0.0, 0),
    ("crossing", 41, "scenario", 0.25, 0),
    ("crossing", 41, "scenario", 0.0, 3),
    ("crossing", 41, "scenario", 0.25, 3),
    ("crossing", 503, "seeded", 0.25, 3),
    ("crossing", 41, "scenario", 1.0, 0),
)


def check(run: dict[str, Any]) -> int:
    """Inspect each request and applied velocity at their respective ticks."""
    json.dumps(run, allow_nan=False)
    frames, config, summary = run["frames"], run["config"], run["summary"]
    assert frames and len(frames) == summary["samples"]
    assert frames[-1]["done"] == summary["outcome"]
    moving = 0
    previous = None
    for tick, frame in enumerate(frames):
        gate = frame["safety"]
        assert tick == frame["tick"] and gate["mode"] == config["safety"]
        assert gate["reason"] != "invalid-request"
        speed = hypot(*frame["applied"])
        moving += speed > 0
        assert max(speed, hypot(*frame["action"])) <= 1.05 + 1e-12
        assert isclose(hypot(*gate["request"]), gate["requested_mps"], abs_tol=1e-12)
        assert isclose(speed, gate["target_mps"], abs_tol=1e-12)
        assert gate["target_mps"] <= gate["requested_mps"]
        if tick and config["safety"] == "supervised":
            if frames[tick - 1]["decision"] in ("hold", "yield", "brake", "relocalize", "arrived"):
                assert speed == 0
        event = frame["agent"]
        if config["reasoning"] == "baseline":
            assert event is None
            continue
        evidence = event["evidence"]
        assert event["tick"] == evidence["tick"] == tick
        assert evidence["goal"] == frame["goal"] and evidence["position"] == frame["ego"]
        assert event["feedback"]["previous_action"] == previous
        assert event["tools"] and all(tool["name"] for tool in event["tools"])
        assert event["policy"] == "lookahead" and event["reason"]
        action = event["action"]
        assert action in event["options"]
        if action in ("hold", "relocalize", "complete"):
            assert hypot(*frame["action"]) == 0
        if evidence["route"] == "yield":
            assert action in ("hold", "relocalize")
        previous = action

    if config["dropout"] == 1:
        assert moving == 0 and summary["outcome"] == "timeout"
        assert all(not f["scan"] and hypot(*f["action"]) == 0 for f in frames)
    else:
        assert moving > 0
        if not config["dropout"] and not config["delay"]:
            assert summary["outcome"] == "goal"
    return moving


def main() -> None:
    print("mode seed layout dropout delay safety reasoning outcome samples moving min_m p99_ms")
    for mode, seed, obstacle, dropout, delay in CASES:
        for safety, reasoning in WORKFLOWS:
            options = dict(
                obstacle=obstacle,
                dropout=dropout,
                delay=delay,
                safety=safety,
                reasoning=reasoning,
                guidance="interactive",
                pass_memory=True,
                calibrated_segmenter=True,
            )
            run = trial(mode, seed, False, **options)
            assert run["mode"] == mode and run["seed"] == seed
            assert all(run["config"][k] == v for k, v in options.items())
            moving = check(run)
            summary = run["summary"]
            print(
                mode,
                seed,
                obstacle,
                dropout,
                delay,
                safety,
                reasoning,
                summary["outcome"],
                summary["samples"],
                moving,
                round(summary["min_clearance"], 4),
                round(summary["handler_p99_ms"], 3),
                flush=True,
            )


if __name__ == "__main__":
    main()

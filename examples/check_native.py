"""Compare full warehouse frames while forbidding individual Python bindings."""

import importlib.abc
import json
import math
import sys
from collections import Counter
from dataclasses import dataclass, field
from typing import Any

PACKAGES = {
    "robotics_belief",
    "perception_lab",
    "prediction_lab",
    "motion_planning_lab",
    "reasoning_lab",
    "control_lab",
    "robotics_safety",
}
BLOCKED = {f"{pkg}.{suffix}" for pkg in PACKAGES for suffix in ("native", "_native")}


class NoComponentBindings(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname: str, path: object = None, target: object = None) -> None:
        if fullname in BLOCKED:
            raise AssertionError(f"Component binding imported: {fullname}")


assert not (BLOCKED & sys.modules.keys()), "Run in a fresh Python process"
sys.meta_path.insert(0, NoComponentBindings())
from navigation import Episode  # noqa: E402


@dataclass(frozen=True)
class Case:
    name: str
    mode: str
    seed: int
    controller: str
    options: dict[str, Any] = field(default_factory=dict)
    edits: dict[int, str] = field(default_factory=dict)
    expected: str | None = None
    reasoning: str = "agent"
    guidance: str = "interactive"


CASES = [
    Case(
        "original",
        "original",
        41,
        "baseline",
        expected="goal",
        reasoning="baseline",
        guidance="local",
    ),
    Case("changed", "changed", 41, "pid", expected="goal"),
    Case(
        "crossing",
        "crossing",
        41,
        "mpc",
        {
            "estimation": "trimmed-mean",
            "belief": "robust",
            "perception": "calibrated",
            "planning": "pass-memory",
        },
        expected="goal",
    ),
    Case(
        "loss-edits",
        "crossing",
        503,
        "pid",
        {
            "noise": 0.03,
            "dropout": 0.25,
            "delay": 3,
            "calibrated_segmenter": True,
            "pass_memory": True,
        },
        {
            5: "east",
            10: "center",
            30: "stop",
            40: "northward",
            50: "remove",
            51: "spawn",
            90: "clear",
        },
    ),
    Case(
        "blind",
        "changed",
        41,
        "mpc",
        {"dropout": 1.0, "delay": 3},
        {5: "east", 7: "southward"},
        "timeout",
    ),
    Case("stale", "original", 41, "pid", {"delay": 4}, expected="timeout"),
]


def compare(ref: object, actual: object, path: str, peak: Counter) -> None:
    if isinstance(ref, dict) and isinstance(actual, dict):
        if ref.keys() != actual.keys():
            raise AssertionError(f"{path} keys differed: {ref.keys() ^ actual.keys()}")
        for k in ref:
            compare(ref[k], actual[k], f"{path}.{k}", peak)
        return
    if isinstance(ref, (list, tuple)) and isinstance(actual, (list, tuple)):
        if len(ref) != len(actual):
            raise AssertionError(f"{path} count {len(ref)} != {len(actual)}")
        for i, (a, b) in enumerate(zip(ref, actual, strict=True)):
            compare(a, b, f"{path}[{i}]", peak)
        return
    if type(ref) in (int, float) and type(actual) in (int, float):
        key = path.split(".", 1)[0].split("[", 1)[0]
        peak[key] = max(peak[key], abs(ref - actual))
        if math.isclose(ref, actual, rel_tol=1e-11, abs_tol=1e-10):
            return
    elif type(ref) is type(actual) and ref == actual:
        return
    raise AssertionError(f"{path}: Python {ref!r}, C++ {actual!r}")


def start(case: Case, backend: str) -> Episode:
    episode = Episode(
        case.mode,
        case.seed,
        backend=backend,
        safety="supervised",
        reasoning=case.reasoning,
        **case.options,
    )
    episode.agent.controller = case.controller
    episode.agent.guidance = case.guidance
    return episode


def validate(frame: dict[str, Any], case: Case, backend: str, tick: int) -> dict[str, Any]:
    frame = json.loads(json.dumps(frame, allow_nan=False))
    assert frame["tick"] == tick and frame["stamp_ns"] == round(tick * 1e9 / 30)
    assert frame["warehouse_methods"]["backend"] == backend
    if case.options.get("calibrated_segmenter"):
        assert frame["warehouse_methods"]["perception"] == "calibrated"
    assert frame["controller"] == case.controller and frame["guidance"] == case.guidance
    assert frame["reasoning"] == case.reasoning
    assert frame["intervention"] == case.edits.get(tick)
    assert frame["task"]["stamp_ns"] == frame["stamp_ns"]
    belief = frame["belief_update"]
    assert belief["fixes"] == len(belief["nis"]) <= 2
    assert all(x >= 0 for x in belief["nis"])
    assert belief["localized"] == (belief["planner_margin"] < 0.2)
    assert belief["planner_margin"] == frame["sigma"]
    if case.reasoning == "agent":
        event = frame["agent"]
        assert event["tick"] == tick and event["action"] in event["options"]
        assert event["evidence"]["localized"] == belief["localized"]
        assert all(tool["name"] for tool in event["tools"])
    else:
        assert frame["agent"] is None
    for path in frame["risk"].values():
        assert len(path) == 3 and all(0 <= p <= 1 for p in path)
    a = frame["safety"]
    assert a["mode"] == "supervised" and a["reason"] != "invalid-request"
    assert tuple(a["velocity"]) == tuple(frame["applied"])
    assert math.hypot(*frame["applied"]) <= a["target_mps"] <= min(a["requested_mps"], 1.5)
    if case.name in ("blind", "stale"):
        assert not any(frame["applied"])
    if case.name == "blind":
        assert not belief["localized"] and not belief["fixes"] and not frame["scan"]
        if tick in case.edits:
            assert a["reason"] == "invalid-range"
    if case.edits.get(tick) in {"center", "clear", "spawn", "remove"}:
        assert a["reason"] == "scene-edit" and not any(frame["applied"])
    assert all(v >= 0 for v in frame["stages"].values())
    return {k: v for k, v in frame.items() if k not in ("ms", "stages", "warehouse_methods")}


def run(case: Case, coverage: Counter) -> None:
    py = start(case, "python")
    try:
        cpp = start(case, "cpp")
        try:
            peak = Counter()
            reasons = Counter()
            moving = 0
            for tick in range(541):
                if tick in case.edits:
                    for e in (py, cpp):
                        e.intervene(case.edits[tick])
                a, b = py.step(), cpp.step()
                left = validate(a, case, "python", tick)
                right = validate(b, case, "cpp", tick)
                assert a["warehouse_methods"] | {"backend": "cpp"} == b["warehouse_methods"]
                for key in left.keys() | right.keys():
                    compare(left[key], right[key], key, peak)
                reasons[b["safety"]["reason"]] += 1
                moving += bool(any(b["applied"]))
                for key in ("risk", "candidate", "objects", "occupied"):
                    coverage[key] += bool(b[key])
                if b["agent"]:
                    coverage["lookahead"] += any(
                        t["name"] == "blockage_lookahead" for t in b["agent"]["tools"]
                    )
                if b["done"]:
                    break
            assert b["done"]
            if case.expected:
                assert b["done"] == case.expected, (case.name, b["done"])
            if case.expected == "goal":
                assert moving > 0
            if case.name == "stale":
                assert reasons["invalid-age"] > 0
            print(
                json.dumps(
                    {
                        "case": case.name,
                        "ticks": tick + 1,
                        "outcome": b["done"],
                        "moving": moving,
                        "safety": reasons,
                        "max_abs": {k: v for k, v in peak.items() if v},
                    }
                ),
                flush=True,
            )
        except Exception:
            print(f"Failure in {case.name} at tick {tick}", file=sys.stderr)
            raise
        finally:
            cpp.close()
    finally:
        py.close()


if __name__ == "__main__":
    coverage = Counter()
    for case in CASES:
        run(case, coverage)
    assert all(coverage[k] for k in ("candidate", "risk", "occupied", "objects", "lookahead")), (
        coverage
    )
    assert "robolab_warehouse" in sys.modules
    assert not (BLOCKED & sys.modules.keys())
    print(json.dumps({"coverage": coverage, "standalone_native_imports": 0}))

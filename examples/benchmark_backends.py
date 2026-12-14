"""Compare Python and C++ in the shared navigation environment.

Interleaved single-process MuJoCo trials. Step time is frame['ms'], covering
the simulated episode handler, excluding trial setup, teardown and scheduling.
Deadline counts here are handler overruns alone. There is no paced dispatch.
"""

import gc
import json
import math
import platform
from collections import Counter, defaultdict
from time import perf_counter_ns, process_time_ns
from typing import Any

import numpy as np
from navigation import trial

BACKENDS = ("python", "cpp")
CASES = (("crossing", 41), ("changed", 41), ("crossing", 503), ("changed", 503))
OPTIONS = {
    "paced": False,
    "safety": "supervised",
    "reasoning": "agent",
    "guidance": "interactive",
    "pass_memory": True,
    "calibrated_segmenter": True,
    "obstacle": "scenario",
    "noise": 0.006,
    "delay": 0,
    "dropout": 0.0,
    "controller": "baseline",
}
type Record = dict[str, Any]


def run(mode: str, seed: int, backend: str) -> tuple[Record, Record]:
    gc.collect()
    start = perf_counter_ns()
    cpu = process_time_ns()
    episode = trial(mode, seed, **OPTIONS, backend=backend)
    cpu_s = (process_time_ns() - cpu) / 1e9
    wall_s = (perf_counter_ns() - start) / 1e9
    summary = episode["summary"]
    assert episode["config"]["backend"] == backend
    return episode, {
        "mode": mode,
        "seed": seed,
        "backend": backend,
        "cpu_s": cpu_s,
        "wall_s": wall_s,
        "samples": summary["samples"],
        "outcome": summary["outcome"],
        "pose_rmse_m": summary["position_rmse"],
        "min_clearance_m": summary["min_clearance"],
        "goal_error_m": summary["goal_error"],
    }


def check(pair: dict[str, Record], maximum: dict[str, float]) -> None:
    a, b = pair["python"], pair["cpp"]
    assert {k: v for k, v in a["config"].items() if k != "backend"} == {
        k: v for k, v in b["config"].items() if k != "backend"
    }
    for x, y in zip(a["frames"], b["frames"], strict=True):
        for key in ("tick", "stamp_ns", "decision", "done"):
            assert x[key] == y[key], (a["mode"], a["seed"], x["tick"], key)
        assert x["agent"]["action"] == y["agent"]["action"]
        assert x["safety"]["reason"] == y["safety"]["reason"]
        for key in (
            "cart",
            "ego",
            "action",
            "applied",
            "cov",
            "error",
            "clearance",
            "nees",
            "nis",
        ):
            left, right = (x, y) if key != "nis" else (x["belief_update"], y["belief_update"])
            p, q = np.asarray(left[key]), np.asarray(right[key])
            assert p.shape == q.shape
            error = float(np.max(np.abs(p - q), initial=0))
            assert math.isfinite(error) and error <= 1e-8, (
                a["mode"],
                a["seed"],
                x["tick"],
                key,
                error,
            )
            maximum[key] = max(maximum[key], error)


def measure() -> Record:
    rows = []
    warmups = []
    maximum: dict[str, float] = defaultdict(float)
    timings: dict[str, list[float]] = defaultdict(list)
    stages: dict[str, dict[str, list[float]]] = {name: defaultdict(list) for name in BACKENDS}
    # Two warmup pairs in opposing orders, then repeat every mode/seed
    # twice, reversing both the order of cases and backend order per case.
    for cycle in (-1, 0, 1):
        order = CASES[:2] if cycle < 0 else (CASES if cycle == 0 else CASES[::-1])
        for mode, seed in order:
            pair: dict[str, Record] = {}
            reverse = (CASES.index((mode, seed)) + max(0, cycle)) % 2
            for backend in BACKENDS[::-1] if reverse else BACKENDS:
                episode, row = run(mode, seed, backend)
                pair[backend] = episode
                row["cycle"] = cycle
                if cycle < 0:
                    warmups.append(row)
                    continue
                batch = [f["ms"] for f in episode["frames"]]
                row.update(
                    median_ms=float(np.median(batch)),
                    p95_ms=float(np.percentile(batch, 95)),
                )
                rows.append(row)
                timings[backend].extend(batch)
                for frame in episode["frames"]:
                    for key, ms in frame["stages"].items():
                        stages[backend][key].append(ms)
            check(pair, maximum)
            del pair, episode
    summary = {}
    for backend, ms in timings.items():
        runs = [row for row in rows if row["backend"] == backend]
        wall_s = sum(r["wall_s"] for r in runs)
        cpu_s = sum(r["cpu_s"] for r in runs)
        summary[backend] = {
            "outcomes": dict(Counter(r["outcome"] for r in runs)),
            "goals": sum(r["outcome"] == "goal" for r in runs),
            "contacts": sum(r["outcome"] == "contact" for r in runs),
            "frames": len(ms),
            "cpu_s": cpu_s,
            "wall_s": wall_s,
            "frames_per_wall_s": len(ms) / wall_s,
            "cpu_ms_per_frame": cpu_s * 1000 / len(ms),
            "median_ms": float(np.median(ms)),
            "p95_ms": float(np.percentile(ms, 95)),
            "p99_ms": float(np.percentile(ms, 99)),
            "max_ms": max(ms),
            "budget_15ms_overruns": sum(t > 15 for t in ms),
            "deadline_30hz_overruns": sum(t > 1000 / 30 for t in ms),
            "stage_median_ms": {k: float(np.median(v)) for k, v in stages[backend].items()},
        }
    speedups = {
        k: summary["python"][k] / summary["cpp"][k]
        for k in ("cpu_s", "wall_s", "median_ms", "p95_ms")
    }
    return {
        "python": platform.python_version(),
        "machine": platform.machine(),
        "options": OPTIONS,
        "warmups": warmups,
        "measured": rows,
        "max_abs_diff": maximum,
        "summary": summary,
        "speedups": speedups,
    }


if __name__ == "__main__":
    print(json.dumps(measure(), indent=2, allow_nan=False))

"""Verify completed benchmark.py JSONL logs and compare paired LIBERO Spatial trials."""

import argparse
import json
import math
import re
from hashlib import sha256
from pathlib import Path
from typing import Any

type Record = dict[str, Any]
type Trials = dict[tuple[int, int], Record]
IDENTITY = ("model", "revision", "control_mode", "horizon", "device")
METRICS = ("success", "steps", "chunks", "seconds", "hz")


def _count(value: object, minimum: int = 0) -> bool:
    return type(value) is int and value >= minimum


def _metric(value: object) -> bool:
    return _count(value) or (type(value) is float and math.isfinite(value) and value >= 0)


def _read(data: bytes) -> tuple[Record, Trials]:
    trials: Trials = {}
    summary = None
    for line in data.splitlines():
        if not line.lstrip().startswith(b"{"):  # Ignore simulator and progress output.
            continue
        row = json.loads(line)
        if summary is not None:
            raise ValueError("Unexpected record after final summary")
        if "trials" in row:
            summary = row
            continue
        seed, task = row["seed"], row["task"]
        if not _count(seed) or not _count(task) or task > 9 or (seed, task) in trials:
            raise ValueError("Invalid or duplicate seed/task")
        if not isinstance(row["prompt"], str) or not row["prompt"].strip():
            raise ValueError("Missing task prompt")
        if not re.fullmatch("[0-9a-f]{64}", row["initial"]):
            raise ValueError("Invalid initial observation hash")
        if type(row["success"]) is not bool or not _count(row["steps"], 1) or row["steps"] > 280:
            raise ValueError("Invalid Spatial outcome or step count")
        if not _count(row["horizon"], 1) or not _count(row["chunks"], 1):
            raise ValueError("Invalid action chunk count")
        if row["chunks"] != math.ceil(row["steps"] / row["horizon"]):
            raise ValueError("Steps do not match the action horizon")
        if not _metric(row["seconds"]) or not row["seconds"] or not _metric(row["hz"]):
            raise ValueError("Invalid trial timing")
        if not math.isclose(row["hz"], row["steps"] / row["seconds"]):
            raise ValueError("Trial throughput does not match elapsed time")
        trials[seed, task] = row
    if not trials or not summary:
        raise ValueError("Missing trials or final summary")
    _verify(summary, trials)
    return summary, trials


def _verify(summary: Record, trials: Trials) -> None:
    rows = trials.values()
    if any(row[k] != summary[k] for row in rows for k in IDENTITY):
        raise ValueError("Mixed policy or device identities")
    seeds = summary["seeds"]
    tasks = {task for _, task in trials}
    if (
        not isinstance(seeds, list)
        or not all(_count(s) for s in seeds)
        or len(seeds) != len(set(seeds))
        or set(trials) != {(seed, task) for seed in seeds for task in tasks}
    ):
        raise ValueError("Incomplete seed/task grid")
    counts = {
        "trials": len(trials),
        "successes": sum(r["success"] for r in rows),
        "chunks": sum(r["chunks"] for r in rows),
    }
    for key, count in counts.items():
        if not _count(summary[key]) or summary[key] != count:
            raise ValueError(f"Incorrect summary {key}")
    if not _count(summary["chunks_late"]) or summary["chunks_late"] > counts["chunks"]:
        raise ValueError("Invalid late chunk count")
    if not all(
        _metric(summary[k]) for k in ("hz", "load_seconds", "budget_ms", "median_ms", "p95_ms")
    ):
        raise ValueError("Invalid timing metrics")
    hz = sum(r["steps"] for r in rows) / sum(r["seconds"] for r in rows)
    if not math.isclose(summary["hz"], hz) or summary["budget_ms"] != summary["horizon"] * 50:
        raise ValueError("Inconsistent throughput or 20 Hz action budget")
    if not isinstance(summary["versions"], dict) or not all(
        summary["versions"].get(name) for name in ("torch", "lerobot", "mujoco", "hf-libero")
    ):
        raise ValueError("Incomplete dependency versions")
    if not all(isinstance(summary[k], str) and summary[k] for k in ("revision", "scene", "model")):
        raise ValueError("Missing model or scene revision")
    if summary["device"] not in ("cpu", "mps", "cuda") or summary["control_mode"] not in (
        "absolute",
        "relative",
    ):
        raise ValueError("Unknown device or controller")
    if summary["device"] == "cuda" and (
        not summary["gpu"]
        or not _count(summary["peak_allocated"])
        or not _count(summary["peak_reserved"], summary["peak_allocated"])
    ):
        raise ValueError("Invalid GPU telemetry")


def compare(paths: list[Path]) -> Record:
    if not paths:
        raise ValueError("Supply at least one benchmark")
    models: Record = {}
    hashes = {}
    paired: Trials = {}
    reference = None
    for path in paths:
        data = path.read_bytes()
        try:
            summary, trials = _read(data)
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            raise ValueError(f"{path}: invalid benchmark ({exc})") from exc
        model = summary["model"]
        if model in models:
            raise ValueError(f"Repeated model {model}")
        context = tuple(summary.get(k) for k in ("versions", "device", "gpu", "scene"))
        if reference is None:
            reference = context
        elif context != reference or trials.keys() != paired.keys():
            raise ValueError(f"{model} has different versions, hardware, scene or trial keys")
        models[model] = summary
        hashes[model] = sha256(data).hexdigest()
        for key, row in trials.items():
            trial = paired.setdefault(
                key,
                dict(
                    seed=key[0],
                    task=key[1],
                    prompt=row["prompt"],
                    initial=row["initial"],
                    models={},
                ),
            )
            if any(row[k] != trial[k] for k in ("prompt", "initial")):
                raise ValueError(f"{model} has a different prompt or initial observation at {key}")
            trial["models"][model] = {k: row[k] for k in METRICS}
    return dict(
        trials=len(paired),
        models=models,
        sha256=hashes,
        episodes=[paired[k] for k in sorted(paired)],
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path, help="One completed log per model")
    args = parser.parse_args()
    try:
        print(json.dumps(compare(args.logs), sort_keys=True, allow_nan=False))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()

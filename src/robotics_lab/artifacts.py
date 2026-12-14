"""Portable trial and navigation records with exact stored frame lookup."""

import hashlib
import json
import re
from pathlib import Path
from typing import Any

type Record = dict[str, Any]


def summary(record: Record) -> Record:
    common = {k: record[k] for k in ("schema", "experiment_id", "package", "seed", "config")}
    if record["schema"] == "robolab.trial.v1":
        return {
            **common,
            "runs": [
                {k: row[k] for k in ("method", "revision", "trial", "elapsed_ns", "metrics")}
                for row in record["runs"]
            ],
        }
    if record["schema"] == "robolab.navigation.v1":
        return {
            **common,
            "mode": record["mode"],
            "summary": record["summary"],
            "run_config": record.get("run_config"),
        }
    raise ValueError("Unknown experiment schema")


def save(record: Record, root: Path) -> Record:
    info = summary(record)
    if not re.fullmatch("[a-f0-9]{32}", record["experiment_id"]):
        raise ValueError("Invalid experiment ID")
    contents = json.dumps(record, allow_nan=False, separators=(",", ":"))
    root.mkdir(parents=True, exist_ok=True)
    path = root / (record["experiment_id"] + ".json")
    with path.open("x", encoding="utf-8") as stream:
        stream.write(contents)
    return {**info, "path": str(path)}


def read(value: str, root: Path) -> Record:
    path = root / f"{value}.json" if re.fullmatch("[0-9a-f]{32}", value) else Path(value)
    raw = path.read_bytes()
    record = json.loads(raw)
    if not isinstance(record, dict):
        raise ValueError("Expected a JSON record")
    if "schema" not in record:
        frames = record.get("frames")
        if not isinstance(frames, list) or not frames or not isinstance(frames[0], dict):
            raise ValueError("Expected a trial, navigation log or Studio recording")
        meta = record.get("meta")
        if (
            isinstance(meta, dict)
            and {"mode", "seed", "count", "outcome"} <= meta.keys()
            and meta["count"] == len(frames)
        ):
            record.update(
                mode=meta["mode"],
                seed=meta["seed"],
                config=meta.get("options"),
                summary={"samples": len(frames), "outcome": meta["outcome"]},
            )
        elif not {"mode", "seed", "summary"} <= record.keys():
            raise ValueError("Unrecognized episode")
        record.setdefault("config", None)
        record.update(
            schema="robolab.navigation.v1",
            package="robotics-lab",
            experiment_id=hashlib.sha256(raw).hexdigest()[:32],
        )
    summary(record)
    if re.fullmatch("[0-9a-f]{32}", value) and record["experiment_id"] != value:
        raise ValueError("Wrong experiment ID")
    return record


def replay(record: Record, frame: int | None) -> Record:
    if frame is None:
        return record
    if record["schema"] != "robolab.navigation.v1":
        raise ValueError("Frame lookup requires a navigation run")
    if not 0 <= frame < len(record["frames"]):
        raise ValueError("Frame out of range")
    return {"experiment_id": record["experiment_id"], "frame": record["frames"][frame]}


def compare(records: list[Record]) -> Record:
    if len(records) < 2 or len({(r["schema"], r["package"]) for r in records}) != 1:
        raise ValueError("Choose at least two experiments from the same package and schema")
    rows = [summary(record) for record in records]
    if len({row["experiment_id"] for row in rows}) != len(rows):
        raise ValueError("Choose distinct experiments")
    return {
        "same_seed": len({r["seed"] for r in rows}) == 1,
        "same_config": None
        if any(row["config"] is None for row in rows)
        else all(
            r["config"] == rows[0]["config"] and r.get("mode") == rows[0].get("mode") for r in rows
        ),
        "experiments": rows,
    }

"""Headless regression checks plus a matched crossing comparison under sensor faults."""

import json
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from navigation import TIMEOUT_TICKS, trial


def check() -> None:
    invalid: list[dict[str, Any]] = [
        {"noise": float("nan")},
        {"noise": -1},
        {"calibrated_segmenter": "false"},
        {"dropout": float("inf")},
        {"dropout": 1.01},
        {"delay": True},
        {"delay": 1.5},
        {"delay": -1},
        {"delay": TIMEOUT_TICKS + 1},
    ]
    for options in invalid:
        try:
            trial("original", 41, False, **options)
        except ValueError:
            continue
        raise AssertionError(options)

    with TemporaryDirectory() as tmp:
        output = Path(tmp) / "episode"
        cli = [
            sys.executable,
            str(Path(__file__).with_name("navigation.py")),
            str(output),
            "--safety",
            "legacy",
            "--modes",
            "crossing",
            "--seeds",
            "1202",
            "--guidance",
            "interactive",
            "--obstacle",
            "seeded",
            "--pass-memory",
            "--calibrated-segmenter",
        ]
        rejected = subprocess.run([*cli, "--dropout", "nan"], capture_output=True)
        assert rejected.returncode == 2 and not output.exists()
        subprocess.run(
            [*cli, "--delay", "3", "--noise", "0.03", "--dropout", "0.25"],
            check=True,
            capture_output=True,
        )
        saved = json.loads((output / "crossing-1202.json").read_bytes())
    config = saved["config"]
    assert config["calibrated_segmenter"] is True
    assert saved["summary"]["outcome"] == "goal"
    assert (config["noise"], config["dropout"], config["delay"]) == (0.03, 0.25, 3)
    repeat = trial(saved["mode"], saved["seed"], **config)
    for tick, (old, new) in enumerate(zip(saved["frames"], repeat["frames"], strict=True)):
        assert old["ego"] == new["ego"] and old["action"] == new["action"]
        assert old["scan"] == new["scan"]
        assert json.loads(json.dumps(new["objects"])) == old["objects"]
        assert old["applied"] == ([0.0, 0.0] if tick <= 3 else saved["frames"][tick - 4]["action"])
    blind = trial("original", 41, False, dropout=1.0)
    assert blind["summary"]["outcome"] == "timeout"
    assert blind["config"]["calibrated_segmenter"] is False
    assert all(not f["scan"] and f["action"] == [0.0, 0.0] for f in blind["frames"])


def compare() -> None:
    cases = {
        "default": {},
        "noise": {"noise": 0.03},
        "loss": {"dropout": 0.25},
        "delay": {"delay": 3},
        "combined": {"noise": 0.03, "dropout": 0.25, "delay": 3},
        "calibrated": {"noise": 0.03, "dropout": 0.25, "delay": 3, "calibrated_segmenter": True},
        "blind": {"dropout": 1.0},
    }
    for case, settings in cases.items():
        for seed in (41, 503, 925, 932):
            for memory in (False, True):
                run = trial(
                    "crossing",
                    seed,
                    False,
                    safety="legacy",
                    guidance="interactive",
                    obstacle="seeded",
                    pass_memory=memory,
                    **settings,
                )
                summary = run["summary"]
                print(
                    case,
                    seed,
                    memory,
                    summary["outcome"],
                    summary["samples"] - 1,
                    round(summary["min_clearance"], 4),
                    flush=True,
                )


if __name__ == "__main__":
    check()
    compare()

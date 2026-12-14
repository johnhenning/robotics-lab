import json
import os
import subprocess
from pathlib import Path
from typing import Any
from unittest.mock import patch

import pytest

from robotics_lab import stack, warehouse


@pytest.mark.parametrize(
    "options",
    [
        {"spin_ns": 0},
        {"safety": "off"},
        {"reasoning": "shell"},
        {"safety": "legacy", "reasoning": "agent"},
        {"reasoning": "apple", "paced": True},
        {"mode": "../bad"},
        {"seed": True},
        {"seed": -1},
        {"seed": 2**32},
        {"paced": 1},
        {"pass_memory": "false"},
        {"calibrated_segmenter": None},
        {"controller": "--help"},
        {"guidance": "unknown"},
        {"noise": float("nan")},
        {"noise": True},
        {"dropout": 1.1},
        {"delay": 541},
        {"delay": 1.0},
        {"obstacle": "other"},
    ],
)
def test_reject_before_launch(options: dict[str, Any]) -> None:
    with patch.object(subprocess, "run") as run, pytest.raises(ValueError):
        warehouse.simulate(options)
    run.assert_not_called()


def test_simulate(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    log = {"frames": [{"tick": 1}], "summary": {"samples": 1}, "timings": [{"missed": False}]}
    monkeypatch.chdir(tmp_path)

    def launch(cmd: list[Any], **kwargs: object) -> subprocess.CompletedProcess:
        assert kwargs["cwd"] == warehouse._ROOT
        output = Path(cmd[cmd.index("--modes") - 1])
        output.mkdir()
        (output / "traffic-7.json").write_text(json.dumps(log))
        return subprocess.CompletedProcess(cmd, 0)

    with patch.object(subprocess, "run", side_effect=launch) as run:
        assert (
            warehouse.simulate(
                dict(
                    mode="traffic",
                    seed=7,
                    paced=True,
                    guidance="interactive",
                    controller="pid",
                    noise=0.1,
                    dropout=0.2,
                    delay=540,
                    obstacle="clear",
                    pass_memory=True,
                    calibrated_segmenter=True,
                )
            )
            == log
        )
    cmd = run.call_args.args[0]
    assert cmd[:3] == ["uv", "run", "--project"]
    i = cmd.index("--modes")
    assert not Path(cmd[i - 1]).exists()
    assert cmd[i - 2] == str(warehouse._ROOT / "examples" / "navigation.py")
    assert cmd[i:] == [
        "--modes",
        "traffic",
        "--seeds",
        "7",
        "--paced",
        "--pass-memory",
        "--calibrated-segmenter",
        "--controller",
        "pid",
        "--guidance",
        "interactive",
        "--obstacle",
        "clear",
        "--noise",
        "0.1",
        "--dropout",
        "0.2",
        "--delay",
        "540",
    ]


def test_launcher_failure() -> None:
    with (
        patch.object(subprocess, "run", side_effect=subprocess.CalledProcessError(1, ["uv"])),
        pytest.raises(RuntimeError, match="exit status 1"),
    ):
        warehouse.simulate({})


def test_checkout(monkeypatch: pytest.MonkeyPatch) -> None:
    """Opt in with the absolute path to a trusted robotics-lab stack checkout."""
    root = os.environ.get("ROBOLAB_TEST_CHECKOUT")
    if not root:
        pytest.skip("Set ROBOLAB_TEST_CHECKOUT to exercise the sibling simulation")
    monkeypatch.setattr(warehouse, "_ROOT", Path(root).resolve())
    result = warehouse.simulate({})
    assert result["seed"] == 41 and result["mode"] == "crossing"
    assert result["summary"]["samples"] == len(result["frames"]) > 0
    assert result["summary"]["outcome"] == result["frames"][-1]["done"]
    assert result["timings"] == [] and result["config"]["paced"] is False
    assert result["config"]["safety"] == "supervised"
    assert result["summary"]["outcome"] == "goal"
    assert all(f["safety"]["velocity"] == f["applied"] for f in result["frames"])
    assert "invalid-request" not in result["summary"]["safety_reasons"]
    agent = warehouse.simulate({"mode": "changed", "reasoning": "agent", "pass_memory": True})
    assert agent["summary"]["outcome"] == "goal"
    assert {"hold", "replan", "complete"} <= agent["summary"]["agent_actions"].keys()
    assert all(f["agent"]["tick"] == f["tick"] for f in agent["frames"])


def test_missing_checkout(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(warehouse, "_ROOT", tmp_path)
    with pytest.raises(RuntimeError, match="editable"):
        warehouse.simulate({})


def test_private_toolchain(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(warehouse, "_ROOT", tmp_path / "robotics-lab")
    monkeypatch.setenv("PATH", "/missing")
    monkeypatch.setenv("CARGO_HOME", str(tmp_path / "configured"))
    monkeypatch.delenv("RUSTUP_HOME", raising=False)
    toolchain = tmp_path / "robotics-core" / ".toolchain"
    cargo = toolchain / "cargo" / "bin" / "cargo"
    cargo.parent.mkdir(parents=True)
    cargo.touch(mode=0o700)
    with patch.object(
        stack.shutil,
        "which",
        side_effect=lambda name, path=None: str(cargo) if path == str(cargo.parent) else None,
    ):
        env = stack.environment(warehouse._ROOT)
    assert env["PATH"] == f"{cargo.parent}{os.pathsep}/missing"
    assert env["CARGO_HOME"] == str(tmp_path / "configured")
    assert env["RUSTUP_HOME"] == str(toolchain / "rustup")
    assert os.environ["PATH"] == "/missing"

"""Optional cross-repository recording checks, including actual RRD validation."""

import shutil
import subprocess
import sys
from pathlib import Path

import pytest


@pytest.mark.parametrize("mode", ["humanoid", "corridor", "replay"])
def test_rrd(tmp_path: Path, mode: str, monkeypatch: pytest.MonkeyPatch) -> None:
    viz = pytest.importorskip("robotics_viz")
    pytest.importorskip("slam_lab" if mode == "replay" else "robotics_sim")
    monkeypatch.setenv("RERUN_STRICT", "1")
    out = tmp_path / "trial.rrd"
    args = [sys.executable, "examples/record_robotics.py", mode, str(out)]
    if mode == "replay":
        for name in ["reference", "trajectory", "trajectory_online"]:
            (tmp_path / f"{name}.tum").write_text("0 0 0 0 0 0 0 1\n1 0 1 0 0 0 0 1\n")
        args.extend(["--run", str(tmp_path)])
    subprocess.run(args, check=True)
    cli = shutil.which("rerun")
    assert cli is not None
    subprocess.run([cli, "rrd", "verify", str(out)], check=True)
    with pytest.raises(FileExistsError):
        with viz.record(out):
            pass

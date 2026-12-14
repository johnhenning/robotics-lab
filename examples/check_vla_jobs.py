"""Exercise Jobs using an offline standard-library worker and disposable pipes."""

import json
import os
import sys
from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, sleep
from unittest.mock import patch

from vla_jobs import Jobs, Record

START = dict(op="start", text="demo", seed=41, task=1)
PNG = "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+jRZsAAAAASUVORK5CYII="


def worker() -> None:
    """Fake a blocking FRAME stream. Deliberately emit logs that must remain private."""
    assert os.environ["HF_HUB_OFFLINE"] == os.environ["TRANSFORMERS_OFFLINE"] == "1"
    assert "PYTHONPATH" not in os.environ and "HF_TOKEN" not in os.environ
    assert sys.argv == ["rollout.py"] and sys.dont_write_bytecode
    req = json.loads(sys.stdin.readline())
    assert req.keys() == {"text", "seed", "task"}
    mode = req["text"]
    Path("pid").write_text(str(os.getpid()))
    print("ignored /private/worker/path")
    print("Traceback: ignored /private/worker/path", file=sys.stderr)
    if mode == "silent":
        sleep(20)
    if mode == "crash":
        raise RuntimeError("/private/worker/path")
    if mode == "large":
        print("FRAME " + "x" * 750000)
        return
    limit = 300 if mode == "timeout" else 3
    for tick in range(limit + 1):
        done = ("timeout" if mode == "timeout" else "goal") if tick == limit else None
        frame = dict(
            tick=tick,
            t=tick / 20,
            dt=0.05,
            decision="SmolVLA",
            backend="LIBERO + MuJoCo",
            limit=limit,
            done=done,
            ms=1.2,
            revision="abc123",
            inference_ms=4.5,
            debug="/private",
            libero=dict(
                task="Pick the black bowl",
                overhead=PNG,
                wrist=PNG,
                state=[0.0] * 8,
                action=[0.0] * 7,
                success=done == "goal",
                debug="/private",
            ),
        )
        if mode == "gap":
            frame["tick"] = 2
        if mode == "nan":
            frame["ms"] = float("nan")
        if mode == "invalid":
            frame["libero"]["overhead"] = "bad image"
        if mode == "overshoot":
            frame["libero"]["action"] = [2] * 7
        if mode == "unbounded":
            frame["limit"] = 301
        print("FRAME " + json.dumps(frame), flush=True)
        if done or sys.stdin.readline().strip() != "next":
            return


def wait(jobs: Jobs, status: str, minimum: int = 0) -> Record:
    until = monotonic() + 4
    while monotonic() < until:
        result = jobs.command({"op": "status"})
        assert "/private" not in json.dumps(result)
        if result["status"] == status and result["count"] >= minimum:
            return result
        sleep(0.01)
    raise AssertionError(f"Expected {status} and at least {minimum} frames")


def reject(jobs: Jobs, req: Record) -> None:
    try:
        jobs.command(req)
    except ValueError:
        return
    raise AssertionError(f"Accepted invalid command {req}")


def reaped(root: Path) -> None:
    pid = int((root / "pid").read_text())
    try:
        os.waitpid(pid, os.WNOHANG)
    except ChildProcessError:
        return
    raise AssertionError("Worker not reaped")


def exercise(root: Path) -> None:
    binary = root / ".venv" / "bin" / "python"
    binary.parent.mkdir(parents=True)
    binary.symlink_to(sys.executable)
    (root / "rollout.py").symlink_to(Path(__file__).resolve())
    with closing(Jobs(root)) as jobs:
        assert jobs.command({"op": "status"})["status"] == "idle"
        for req in (
            {},
            dict(op="status", tick=0),
            dict(START, text="  "),
            dict(START, text="x" * 181),
            dict(START, text="a\nb"),
            dict(START, task=10),
            dict(START, seed=True),
            dict(START, seed=1000000),
            dict(START, seed=-1),
            dict(START, command="override"),
            dict(op="cancel", id=""),
        ):
            reject(jobs, req)
        job = jobs.command(START)
        assert job["status"] == "starting" and not job["frame"]
        uid = job["id"]
        jobs.command(dict(op="pause", id=uid))
        reject(jobs, START)
        reject(jobs, dict(op="cancel", id="stale"))
        reject(jobs, dict(op="resume"))
        wait(jobs, "paused", 1)
        sleep(0.05)
        assert jobs.command(dict(op="status", id=uid))["count"] == 1
        jobs.command(dict(op="resume", id=uid))
        end = wait(jobs, "success", 4)
        assert end["frame"]["tick"] == 3 and end["frame"]["libero"]["success"]
        assert end["frame"]["revision"] == "abc123" and end["frame"]["inference_ms"] == 4.5
        reaped(root)
        assert len(end["actions"]) == 4
        reject(jobs, dict(op="export", id="stale"))
        assert jobs.command(dict(op="export", id=uid))["frames"][-1] == end["frame"]
        end["frame"]["libero"]["action"][0] = 99
        assert jobs.command(dict(op="status"))["frame"]["libero"]["action"][0] == 0
        assert jobs.command(dict(op="status", tick=1))["frame"]["tick"] == 1
        for tick in (-1, 4, 1.0, True):
            reject(jobs, dict(op="status", tick=tick))
        reject(jobs, dict(op="cancel", id=uid))
        jobs.command(dict(START, text="timeout"))
        end = wait(jobs, "timeout", 301)
        assert end["frame"]["tick"] == 300
        for mode in ("crash", "gap", "large", "nan", "invalid", "overshoot", "unbounded"):
            jobs.command(dict(START, text=mode))
            assert wait(jobs, "failed")["count"] == 0
            reaped(root)
        for mode in ("silent", "paused"):
            (root / "pid").unlink()
            uid = jobs.command(dict(START, text=mode))["id"]
            if mode == "paused":
                jobs.command(dict(op="pause", id=uid))
                wait(jobs, "paused", 1)
            else:
                until = monotonic() + 2
                while not (root / "pid").exists() and monotonic() < until:
                    sleep(0.01)
            result = jobs.command(dict(op="cancel", id=uid))
            assert result["status"] == "cancelled"
            reaped(root)
        with patch("vla_jobs.SECONDS", 0.4):
            uid = jobs.command(START)["id"]
            jobs.command(dict(op="pause", id=uid))
            assert wait(jobs, "timeout")["reason"]
            reaped(root)
        jobs.command(START)
        wait(jobs, "success", 4)
    with closing(Jobs(root / "missing")) as unavailable:
        unavailable.command(START)
        assert wait(unavailable, "failed")["reason"]


if __name__ == "__main__":
    if Path(sys.argv[0]).name == "rollout.py":
        worker()
    else:
        with TemporaryDirectory() as tmp:
            exercise(Path(tmp))
        print(
            "Offline child protocol, validation, replay, pause, cancellation, timeout and cleanup passed"
        )

"""Single-process job runner for the optional offline simulated LIBERO worker."""

import atexit
import json
import os
from base64 import b64decode
from collections.abc import Iterator
from copy import deepcopy
from math import isfinite
from pathlib import Path
from selectors import EVENT_READ, DefaultSelector
from struct import unpack
from subprocess import DEVNULL, PIPE, Popen, TimeoutExpired
from threading import Condition, Thread
from time import monotonic
from typing import Any
from uuid import uuid4

type Record = dict[str, Any]
SECONDS = 8 * 60
LIMIT = 300
MAX_IMAGE = 360_000  # Base64 of a 256 x 256 RGBA PNG, including encoder overhead.
MAX_LINE = MAX_IMAGE * 2 + 8192


def _integer(value: object, high: int) -> bool:
    return type(value) is int and 0 <= value <= high


def _string(value: object, limit: int = 180) -> bool:
    return (
        isinstance(value, str)
        and 0 < len(value) <= limit
        and value.isprintable()
        and bool(value.strip())
    )


def _number(value: object) -> bool:
    return isinstance(value, (float, int)) and not isinstance(value, bool) and isfinite(value)


def _png(text: str) -> None:
    if not isinstance(text, str) or len(text) > MAX_IMAGE:
        raise ValueError
    data = b64decode(text, validate=True)
    if (
        len(data) < 45
        or data[:16] != b"\x89PNG\r\n\x1a\n\0\0\0\rIHDR"
        or data[-8:] != b"IEND\xaeB\x60\x82"
    ):
        raise ValueError
    if not all(0 < size <= 256 for size in unpack(">II", data[16:24])):
        raise ValueError


def _frame(line: bytes, index: int) -> Record:
    item = json.loads(line)
    if (
        not _integer(item["tick"], LIMIT)
        or item["tick"] != index
        or not _integer(item["limit"], LIMIT)
    ):
        raise ValueError
    if index > item["limit"] or item["done"] not in (None, "goal", "timeout", "failed"):
        raise ValueError
    if any(not _number(item[k]) or item[k] < 0 for k in ("t", "dt", "ms")) or not item["dt"]:
        raise ValueError
    if not _string(item["decision"]) or not _string(item["backend"]):
        raise ValueError
    obs = item["libero"]
    if not (_integer(obs["task"], 9) or _string(obs["task"])) or type(obs["success"]) is not bool:
        raise ValueError
    if obs["success"] != (item["done"] == "goal"):
        raise ValueError
    for key in ("overhead", "wrist"):
        _png(obs[key])
    for key, size in (("state", 8), ("action", 7)):
        vector = obs[key]
        if (
            not isinstance(vector, list)
            or len(vector) != size
            or not all(_number(v) for v in vector)
        ):
            raise ValueError
    if any(abs(v) > 1 for v in obs["action"]):
        raise ValueError
    # Pass only the public telemetry contract, never logging or exception fields.
    frame = {k: item[k] for k in ("tick", "limit", "done", "dt", "t", "ms", "backend", "decision")}
    frame["libero"] = {
        k: obs[k] for k in ("task", "overhead", "wrist", "state", "action", "success")
    }
    for incoming, outgoing in ((item, frame), (obs, frame["libero"])):
        if "revision" in incoming:
            if not _string(incoming["revision"], 64) or any(
                c in incoming["revision"] for c in ("/", "\\")
            ):
                raise ValueError
            outgoing["revision"] = incoming["revision"]
        if "inference_ms" in incoming:
            if not _number(incoming["inference_ms"]) or incoming["inference_ms"] < 0:
                raise ValueError
            outgoing["inference_ms"] = incoming["inference_ms"]
    return frame


def _stop(proc: Popen[bytes]) -> None:
    if proc.stdin:
        try:
            proc.stdin.write(b"cancel\n")
        except OSError:
            pass
        proc.stdin.close()
    if proc.stdout:
        proc.stdout.close()
    try:
        proc.wait(0.35)
    except TimeoutExpired:
        proc.terminate()
        try:
            proc.wait(0.35)
        except TimeoutExpired:
            proc.kill()
            proc.wait()


class Jobs:
    """Keep only the current rollout in RAM and acknowledge one worker frame at a time."""

    def __init__(self, worker: Path) -> None:
        self.worker = worker.resolve()
        self.lock = Condition()
        self.thread: Thread | None = None
        self.frames: list[Record] = []
        self.job = dict(id="", status="idle", text="", task=0, seed=0, reason="")
        self.deadline = 0.0
        atexit.register(self.close)

    def command(self, req: Record) -> Record:
        with self.lock:
            if not isinstance(req, dict):
                raise ValueError("Expected a job command")
            op = req.get("op")
            if op == "start":
                if self.thread is not None:
                    raise ValueError("A LIBERO simulation is already active")
                if (
                    req.keys() != {"op", "text", "seed", "task"}
                    or not _string(req["text"])
                    or not _integer(req["seed"], 999999)
                    or not _integer(req["task"], 9)
                ):
                    raise ValueError("Supply a short instruction, seed and task 0–9")
                params = {k: req[k] for k in ("text", "seed", "task")}
                self.job = dict(**params, id=uuid4().hex, status="starting", reason="")
                self.frames.clear()
                self.deadline = monotonic() + SECONDS
                self.thread = Thread(target=self._run, args=(params,), daemon=True, name="libero")
                self.thread.start()
            elif op == "export":
                if (
                    req.keys() != {"op", "id"}
                    or req["id"] != self.job["id"]
                    or self.thread is not None
                    or not self.frames
                ):
                    raise ValueError("Choose a completed run")
                return dict(self.job, frames=deepcopy(self.frames))
            elif op == "status":
                if (
                    not req.keys() <= {"op", "tick", "id"}
                    or req.get("id", self.job["id"]) != self.job["id"]
                ):
                    raise ValueError("Unknown simulation")
                if "tick" in req and not _integer(req["tick"], len(self.frames) - 1):
                    raise ValueError("Frame unavailable")
            elif op in ("pause", "resume", "cancel"):
                if req.keys() != {"op", "id"} or self.thread is None or req["id"] != self.job["id"]:
                    raise ValueError("Unknown or finished simulation")
                if op == "cancel":
                    self._cancel()
                    result = dict(
                        self.job,
                        count=len(self.frames),
                        frame=deepcopy(self.frames[-1]) if self.frames else None,
                    )
                    stopping = self.thread
                    self.lock.wait_for(lambda: self.thread is not stopping, timeout=2)
                    return result
                elif op == "pause" and self.job["status"] in ("starting", "running"):
                    self.job["status"] = "paused"
                elif op == "resume" and self.job["status"] == "paused":
                    self.job["status"] = "running" if self.frames else "starting"
                    self.lock.notify_all()
                else:
                    raise ValueError("Invalid simulation state")
            else:
                raise ValueError("Unknown simulation command")
            frame = self.frames[req.get("tick", -1)] if self.frames else None
            return dict(
                self.job,
                count=len(self.frames),
                frame=deepcopy(frame),
                actions=[f["libero"]["action"].copy() for f in self.frames],
            )

    def _cancel(self) -> None:
        self.job.update(status="cancelled", reason="Stopped by request")
        self.lock.notify_all()

    def close(self) -> None:
        with self.lock:
            thread = self.thread
            if thread:
                self._cancel()
        if thread:
            thread.join(timeout=2)

    def _remaining(self) -> float:
        if self.job["status"] == "cancelled":
            raise InterruptedError
        seconds = self.deadline - monotonic()
        if seconds <= 0:
            raise TimeoutError
        return seconds

    def _lines(self, proc: Popen[bytes]) -> Iterator[bytes]:
        # A bounded read keeps cancellation and the wall deadline effective even
        # when a model is loading, the child is silent or a newline is missing.
        assert proc.stdout
        pending = bytearray()
        with DefaultSelector() as selector:
            selector.register(proc.stdout, EVENT_READ)
            while True:
                with self.lock:
                    wait = min(0.1, self._remaining())
                if not selector.select(wait):
                    continue
                data = os.read(proc.stdout.fileno(), 65536)
                if not data:
                    return
                pending.extend(data)
                while (end := pending.find(b"\n")) >= 0:
                    if end > MAX_LINE:
                        raise ValueError
                    if pending.startswith(b"FRAME "):
                        yield bytes(pending[6:end])
                    del pending[: end + 1]
                if len(pending) > MAX_LINE:
                    raise ValueError

    def _run(self, params: Record) -> None:
        status, reason = "failed", "The simulation worker stopped unexpectedly"
        proc = None
        try:
            env = {
                k: os.environ[k]
                for k in (
                    "HOME",
                    "PATH",
                    "TMPDIR",
                    "LANG",
                    "MUJOCO_GL",
                )
                if k in os.environ
            }
            env.update(
                HF_HUB_OFFLINE="1",
                TRANSFORMERS_OFFLINE="1",
                HF_HUB_DISABLE_TELEMETRY="1",
                HF_DATASETS_OFFLINE="1",
                TOKENIZERS_PARALLELISM="false",
                PYTHONUNBUFFERED="1",
            )
            proc = Popen(
                [str(self.worker / ".venv/bin/python"), "-B", "rollout.py"],
                cwd=self.worker,
                stdin=PIPE,
                stdout=PIPE,
                stderr=DEVNULL,
                env=env,
                bufsize=0,
            )
            assert proc.stdin
            proc.stdin.write(json.dumps(params, ensure_ascii=False).encode() + b"\n")
            for line in self._lines(proc):
                frame = _frame(line, len(self.frames))
                with self.lock:
                    self._remaining()
                    self.frames.append(frame)
                    if frame["done"] or frame["tick"] >= frame["limit"]:
                        status = {"goal": "success", "failed": "failed"}.get(
                            frame["done"], "timeout"
                        )
                        reason = "The simulation failed" if status == "failed" else ""
                        break
                    while self.job["status"] == "paused":
                        self.lock.wait(self._remaining())
                    self._remaining()
                    self.job["status"] = "running"
                    proc.stdin.write(b"next\n")
        except InterruptedError:
            pass
        except TimeoutError:
            status, reason = "timeout", "The worker exceeded its time budget"
        except ValueError, TypeError, KeyError, OverflowError, RecursionError:
            reason = "The simulation worker returned invalid telemetry"
        except OSError:
            reason = "The simulation worker is unavailable"
        finally:
            try:
                if proc:
                    _stop(proc)
            finally:
                with self.lock:
                    if self.job["status"] != "cancelled":
                        self.job.update(status=status, reason=reason)
                    self.thread = None
                    self.lock.notify_all()

"""Single-process job runner for the optional offline simulated LIBERO worker."""

import atexit
import json
import os
import re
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
MODELS = {"smolvla": "SmolVLA", "pi05": "π₀.₅", "xvla": "X-VLA", "openvla": "OpenVLA 7B"}
REMOTE = (
    "cd ~/.robotics-lab/vla/worker && exec flock -n -E 75 -F ../benchmark.lock "
    "env ROBOLAB_VLA_CUDA=1 MUJOCO_GL=egl "
    "PYOPENGL_PLATFORM=egl HF_HUB_OFFLINE=1 TOKENIZERS_PARALLELISM=false "
    "OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 .venv/bin/python -u -B supervise.py"
)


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


def _frame(line: bytes, index: int, model: str, remote: bool) -> Record:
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
    backends = ("LIBERO + CUDA",) if remote else ("LIBERO + MPS", "LIBERO + CPU")
    if not _string(item["decision"]) or item["backend"] not in backends:
        raise ValueError
    obs = item["libero"]
    # The original local SmolVLA worker predates explicit policy and controller fields.
    mode = "absolute" if model == "xvla" else "relative"
    if item.get("model", None if remote else "smolvla") != model:
        raise ValueError
    if obs.get("control_mode", None if remote else "relative") != mode:
        raise ValueError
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
    bounds = (2, 2, 2, 3.15, 3.15, 3.15, 1) if mode == "absolute" else (1,) * 7
    if any(abs(v) > bound for v, bound in zip(obs["action"], bounds, strict=True)):
        raise ValueError
    # Pass only the public telemetry contract, never logging or exception fields.
    frame = {k: item[k] for k in ("tick", "limit", "done", "dt", "t", "ms", "backend", "decision")}
    frame["model"] = model
    frame["libero"] = {
        k: obs[k] for k in ("task", "overhead", "wrist", "state", "action", "success")
    }
    frame["libero"]["control_mode"] = mode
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
        self.alias = os.environ.get("ROBOLAB_VLA_SSH_HOST", "")
        self.enabled = {
            name.strip()
            for name in os.environ.get("ROBOLAB_VLA_TESTBENCH", "").split(",")
            if name.strip()
        }
        if not self.enabled <= MODELS.keys():
            raise ValueError("Unknown model in ROBOLAB_VLA_TESTBENCH")
        if self.enabled and not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}", self.alias):
            raise ValueError("Configure a valid SSH alias in ROBOLAB_VLA_SSH_HOST")
        self.models = []
        for name, label in MODELS.items():
            hosts = ["local"] if name == "smolvla" else []
            if name in self.enabled:
                hosts.append("testbench")
            self.models.append(dict(id=name, label=label, hosts=hosts))
        self.lock = Condition()
        self.thread: Thread | None = None
        self.frames: list[Record] = []
        self.job = dict(
            id="", status="idle", text="", task=0, seed=0, reason="", model="smolvla", host="local"
        )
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
                    req.keys() - {"model", "host"} != {"op", "text", "seed", "task"}
                    or not _string(req["text"])
                    or not _integer(req["seed"], 999999)
                    or not _integer(req["task"], 9)
                ):
                    raise ValueError("Supply a short instruction, seed and task 0–9")
                model = req.get("model", "smolvla")
                host = req.get("host", "local")
                if not any(m["id"] == model and host in m["hosts"] for m in self.models):
                    raise ValueError("Choose an available model and host")
                params = {k: req[k] for k in ("text", "seed", "task")}
                if host == "testbench":
                    params["model"] = model
                self.job = dict(
                    params, model=model, host=host, id=uuid4().hex, status="starting", reason=""
                )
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
                return dict(self.job, models=deepcopy(self.models), frames=deepcopy(self.frames))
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
                        models=deepcopy(self.models),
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
                models=deepcopy(self.models),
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
            remote = "model" in params
            command = [str(self.worker / ".venv/bin/python"), "-B", "rollout.py"]
            if remote:
                command = [
                    "ssh",
                    "-T",
                    "-o",
                    "BatchMode=yes",
                    "-o",
                    "ConnectTimeout=8",
                    "-o",
                    "ServerAliveInterval=10",
                    "-o",
                    "ServerAliveCountMax=2",
                    self.alias,
                    REMOTE,
                ]
            proc = Popen(
                command,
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
                frame = _frame(line, len(self.frames), params.get("model", "smolvla"), remote)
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
            else:
                # SSH propagates the lock conflict exit code and connection failures.
                if remote:
                    code = proc.wait(timeout=min(1, self._remaining()))
                    if code == 75:
                        reason = "The testbench is busy. Retry when the current GPU job finishes."
                    elif code == 255:
                        reason = "The testbench connection is unavailable"
        except TimeoutExpired:
            reason = "The simulation worker closed its output unexpectedly"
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

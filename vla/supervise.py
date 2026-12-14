"""Hold the remote GPU lock until the rollout exits, even on SSH disconnect."""

import os
import signal
import sys
from contextlib import suppress
from pathlib import Path
from select import select
from subprocess import PIPE, Popen, TimeoutExpired
from time import monotonic
from types import FrameType

SECONDS = 8 * 60


def _stop(child: Popen[bytes]) -> None:
    if child.poll() is not None:
        return
    with suppress(ProcessLookupError):
        os.killpg(child.pid, signal.SIGTERM)
    try:
        child.wait(timeout=0.2)
    except TimeoutExpired:
        with suppress(ProcessLookupError):
            os.killpg(child.pid, signal.SIGKILL)
        child.wait()


def supervise(worker: Path, seconds: float = SECONDS) -> int:
    """Forward complete lines, retaining control during a stalled model load."""
    deadline = monotonic() + min(seconds, SECONDS)
    stopping = False

    def stop(signum: int, frame: FrameType | None) -> None:
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, stop)

    # Keep the externally inherited flock in this supervisor. The rollout writes
    # frames straight to SSH, so a full stdout pipe cannot block cancellation.
    command = [sys.executable, "-u", "-B", str(worker)]
    with Popen(command, stdin=PIPE, bufsize=0, start_new_session=True) as child:
        try:
            assert child.stdin
            sink = child.stdin.fileno()
            os.set_blocking(sink, False)
            partial = b""
            queued = bytearray()
            while child.poll() is None:
                left = deadline - monotonic()
                if left <= 0:
                    return 124
                if stopping:
                    return 0
                readable, writable, _ = select([0], [sink] if queued else [], [], min(0.05, left))
                if readable:
                    chunk = os.read(0, 4096)
                    if not chunk:
                        return 0
                    lines = (partial + chunk).split(b"\n")
                    partial = lines.pop()
                    for line in lines:
                        if line.strip() == b"cancel":
                            return 0
                        queued.extend(line + b"\n")
                    # A normal job sends one JSON request and at most 300 next lines.
                    if len(queued) + len(partial) > 16384:
                        return 1
                if writable:
                    try:
                        sent = os.write(sink, queued)
                    except BlockingIOError:
                        continue
                    except BrokenPipeError:
                        return 1
                    del queued[:sent]
            return child.returncode
        finally:
            _stop(child)


if __name__ == "__main__":
    raise SystemExit(supervise(Path(__file__).with_name("rollout.py")))

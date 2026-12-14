"""Exercise the SSH worker guard with local subprocesses and no model imports."""

import os
import signal
import sys
from pathlib import Path
from select import select
from subprocess import PIPE, Popen
from time import monotonic, sleep

from supervise import supervise


def worker() -> None:
    # Make a stuck inference ignore TERM so the guard has to kill and reap it.
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    print(os.getpid(), flush=True)
    if sys.stdin.buffer.readline() == b'{"task":0}\n':
        for tick in range(301):
            print("FRAME", tick, flush=True)
            if tick < 300:
                assert sys.stdin.buffer.readline() == b"next\n"
    else:
        sleep(15)


def read(proc: Popen[bytes]) -> bytes:
    assert proc.stdout and select([proc.stdout], [], [], 3)[0], "Worker output stalled"
    return proc.stdout.readline()


def check(case: str) -> None:
    command = [sys.executable, "-B", __file__, case]
    with Popen(command, stdin=PIPE, stdout=PIPE, bufsize=0) as proc:
        assert proc.stdin
        pid = int(read(proc))
        if case == "normal":
            # One fragmented request and two adjacent acknowledgements exercise
            # both pipe boundaries, then alternate fast frame reads and writes.
            proc.stdin.write(b'{"ta')
            proc.stdin.write(b'sk":0}\nnext\nnext\n')
            for tick in range(301):
                assert read(proc) == f"FRAME {tick}\n".encode()
                if 2 <= tick < 300:
                    proc.stdin.write(b"next\n")
        else:
            proc.stdin.write(b"hang\n")
            if case == "cancel":
                proc.stdin.write(b"next\ncan")
                proc.stdin.write(b"cel\n")
            elif case == "eof":
                proc.stdin.close()
            elif case == "hangup":
                proc.send_signal(signal.SIGHUP)
        start = monotonic()
        status = proc.wait(timeout=3)
        assert status == (124 if case == "timeout" else 0), (case, status)
        assert case == "timeout" or monotonic() - start < 1.5
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return
        raise AssertionError(f"Worker survived {case}")


if __name__ == "__main__":
    if os.environ.get("_ROBOLAB_GUARD_TEST"):
        worker()
    elif len(sys.argv) > 1:
        os.environ["_ROBOLAB_GUARD_TEST"] = "1"
        raise SystemExit(supervise(Path(__file__), 1 if sys.argv[1] == "timeout" else 5))
    else:
        for name in ("normal", "cancel", "eof", "hangup", "timeout"):
            check(name)
            print(name, "passed")

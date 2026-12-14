# Runtime and transport

Use the C++20 scheduler in `robotics-runtime` to release callbacks against a host clock. Use the optional Rust channel in `robotics-core` to pass sensor data between stages with explicit acquisition and availability timestamps. Both run inside the calling process. Neither supplies hard real-time scheduling or cross-host delivery.

## Build the native components

Start each shell block in the parent robotics workspace, with the repositories side by side. Use Python 3.14, uv, a C++20 compiler and stable Rust 1.90 or newer with Cargo. The commands below use a POSIX shell. On a fresh machine, dependency resolution may require network access.

```sh
(
  set -e
  cd robotics-runtime
  uv sync --locked --reinstall-package robotics-runtime
  mkdir -p reports
  c++ -std=c++20 -Wall -Wextra -Werror -Iinclude tests/native.cpp \
    -pthread -o reports/runtime-test
  reports/runtime-test
  uv run --no-sync pytest -q
  uv build --wheel
)
```

The scheduler is header-only for C++ callers. Add the repository with CMake `add_subdirectory` and link the `robotics_runtime` interface target. The Python wheel builds `robotics_runtime._native` from `src/bindings.cpp` with pybind11. Reinstall after editing C++ headers or bindings. A stale extension can reject new arguments even when the Python sources are current.

```sh
(
  set -e
  cd robotics-core
  uv sync --locked
  cargo test --locked --manifest-path native/Cargo.toml
  uv build --python 3.14 --wheel native --out-dir dist
  uv pip install --python .venv/bin/python --no-deps --reinstall dist/robotics_transport-*.whl
  uv run --no-sync pytest -q
  cd ..
  uv run --project robotics-core --no-sync robotics-lab/examples/handbook/transport.py
)
```

Build the transport wheel on each target platform. Keep a single matching wheel in `robotics-core/dist` before installing. The final command [checks delivery](#verify-delivery-and-freshness) through the installed extension. Maturin builds the PyO3 bridge with the crate's `python` feature. The core Python package also works without the extension, but creating a channel requires it. An exact `uv sync` can remove the extra wheel. Reinstall it after syncing. For `uv run robolab navigation`, set `ROBOTICS_TRANSPORT` to the wheel path as described in the [build guide](builds.md#run-the-public-examples).

## Schedule a finite lane

The [scheduler example](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/schedule.py) checks that all 30 callbacks run in order. It prints deadline misses, budget overruns, completion rate in Hz and response times in nanoseconds.

```sh
uv run --project robotics-runtime --no-sync robotics-lab/examples/handbook/schedule.py
```

One dispatch runs one non-preemptive lane on the caller. Each task releases at `phase_ns + index * period_ns`. The default deadline is one period after release. A blocked callback delays all ready work on that lane. A callback exception stops the lane. The GIL is released during native waits and reacquired for Python callbacks.

- `policy="edf"` runs the earliest absolute deadline first among ready jobs.
- `policy="fixed"` gives higher numeric priorities precedence, breaking ties by deadline.
- `drop_expired=True` skips a job whose start reaches or exceeds its deadline. The default executes it and records a miss.
- `spin_ns=0` uses the original sleep. Positive values up to 1,000,000 enable shorter sleeps and a bounded final busy wait. CPU use can approach a full core for short periods.

To extend the native executor, implement a clock with `reset()`, `now()` and `wait_until(offset)` in steady nanosecond offsets. The fake clock in `robotics-runtime/tests/native.cpp` tests ordering and expiry without wall-clock noise. Preserve the stop-token checks between jobs and during long waits. Keep I/O and reporting outside callbacks.

## Interpret a trace

`robotics_runtime.telemetry.summarize` groups events by task ID. The following fields use nanoseconds.

| Field | Calculation | Diagnostic use |
|---|---|---|
| `dispatch_delay_ns` | start − release | Wakeup delay and earlier jobs |
| `callback_ns` | finish − start | Callback duration including GIL acquisition |
| `response_ns` | finish − release | Total time from release to completion |

Distributions include p50, p95, p99 and maximum for completed callbacks. Dropped jobs count as misses and have no callback timing. A nonzero budget is exceeded only when callback duration is strictly greater than the budget. A deadline miss starts at equality. Completion Hz uses intervals between the first and last completed callbacks and can hide leading or trailing drops.

Run `uv run --project robotics-runtime --no-sync python robotics-runtime/examples/compare_wait.py` and repeat with `--reverse` to measure timer behavior in both orders. The example compares 301 empty Python callbacks per setting. Process CPU is a percentage of one core. Compare an actual workload separately using the [experiment guide](experiments.md).

## Verify delivery and freshness

Rerun the [transport check](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/transport.py) after changing the native bridge. It sends one simulated camera frame, checks that it stays unavailable until its release, and verifies an age of 50 ns and a wait of 30 ns before printing queue statistics.

```sh
uv run --project robotics-core --no-sync robotics-lab/examples/handbook/transport.py
```

Use one producer, one frame and one clock per channel. Sequence IDs must increase. Acquisition and availability timestamps may stay equal or increase. Start a fresh channel after a clock reset. FIFO rejects a full send and permits retrying the same sequence. The `latest` policy requires capacity one and overwrites pending data. Closing stops sends while queued samples can still drain.

Check `stats()` for full, overwritten, expired and skipped sequence counts (`gaps`). A sample at exactly the age limit remains valid. Only successful deliveries update `timing()`. Age starts at acquisition, wait starts at declared availability, and both end at receive time. These intervals come from caller-supplied timestamps. A zero simulated age says nothing about host latency.

## Schedule independent experiments

Use `robotics_runtime.batch.run_batch` for trusted local callables. Each `Job` has a unique ID, a slot requirement and an optional exclusive deadline measured from the batch epoch, including queue time. Admission is FIFO and outcomes preserve input order. The default batch capacity is 64 jobs.

Signal cancellation with `job.cancel.set()` and poll `ctx.stop_requested()` between bounded units of work. A running callback holds its slots until it returns. A queued timeout is detected at dispatch. Ordinary exceptions mark that job failed. Slot counts are logical reservations, without OS resource enforcement or process isolation.

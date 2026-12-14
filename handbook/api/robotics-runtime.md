# robotics-runtime

Schedule callbacks and measure execution.

[All packages](index.md) · [Source at `8aaf031a0f`](https://github.com/johnhenning/robotics-runtime/tree/8aaf031a0f831bdfca576d964767365b0106bcd8/src)

## `robotics_runtime.batch`

Bounded local batches of trusted, cooperatively cancellable experiments.

### `Context`

```python
@dataclass(frozen=True, slots=True)
class Context:
    job_id: str
    slots: int
    def stop_requested(self) -> bool: ...
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/batch.py#L14)

### `Job`

```python
@dataclass(frozen=True, slots=True)
class Job:
    job_id: str
    callback: Callable[[Context], object]
    slots: int = 1
    deadline_ns: int | None = None
    cancel: Event = field(default_factory=Event)
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/batch.py#L27)

### `Outcome`

```python
@dataclass(frozen=True, slots=True)
class Outcome:
    job_id: str
    status: Status
    start_ns: int | None
    finish_ns: int
    missed: bool
    value: object = None
    error_type: str | None = None
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/batch.py#L36)

### `run_batch`

Admit FIFO within a slot budget. Deadlines are relative to the batch epoch.

```python
def run_batch(
    jobs: Sequence[Job],
    *,
    slots: int=1,
    capacity: int=64,
) -> tuple[Outcome, ...]: ...
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/batch.py#L81)

## `robotics_runtime.methods`

Compare the native dispatcher on one synthetic, non-preemptive lane.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/methods.py#L75)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/methods.py#L89)

## `robotics_runtime.scheduler`

Finite, non-preemptive C++20 scheduling lanes. All offsets are nanoseconds.

### `Event`

```python
class Event(NamedTuple):
    task: int
    index: int
    release_ns: int
    deadline_ns: int
    start_ns: int
    finish_ns: int
    dropped: bool
    missed: bool
    overrun: bool
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/scheduler.py#L12)

### `Task`

```python
@dataclass(frozen=True)
class Task:
    period_ns: int
    count: int
    callback: Callable[[int], None]
    deadline_ns: int | None = None
    budget_ns: int = 0
    priority: int = 0
    drop_expired: bool = False
    phase_ns: int = 0
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/scheduler.py#L25)

### `run`

Run callbacks on the calling thread. Higher priorities run first under fixed.

```python
def run(
    tasks: Sequence[Task],
    *,
    policy: str='edf',
    spin_ns: int=0,
) -> list[Event]: ...
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/scheduler.py#L41)

### `replay`

Deliver every sample in order. Exclude the sentinel tail from deadline scoring.

```python
def replay(
    offsets_ns: Sequence[int],
    push: Callable[[int], None],
    *,
    spin_ns: int=0,
) -> list[Event]: ...
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/scheduler.py#L64)

## `robotics_runtime.telemetry`

Post-dispatch measurements for one finite lane. Never runs inside a callback.

### `Distribution`

```python
@dataclass(frozen=True)
class Distribution:
    p50: float
    p95: float
    p99: float
    maximum: int
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/telemetry.py#L11)

### `TaskReport`

```python
@dataclass(frozen=True)
class TaskReport:
    jobs: int
    dropped: int
    scored: int
    misses: int
    overruns: int
    completion_hz: float | None
    response_ns: Distribution | None
    dispatch_delay_ns: Distribution | None
    callback_ns: Distribution | None
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/telemetry.py#L19)

### `summarize`

Group one dispatch by task. The replay sentinel affects deadline scoring only.

```python
def summarize(events: Iterable[Event]) -> dict[int, TaskReport]: ...
```

[View source](https://github.com/johnhenning/robotics-runtime/blob/8aaf031a0f831bdfca576d964767365b0106bcd8/src/robotics_runtime/telemetry.py#L44)

# robotics-core

Timestamp observations and transport messages.

[All packages](index.md) · [Source at `21690c4446`](https://github.com/johnhenning/robotics-core/tree/21690c4446b5eda665f9e5c306259e9a24169351/src)

## `robotics_core.methods`

Evaluate synchronization policies for delayed position samples on a shared clock.

### `synchronize`

Query a sorted, already available sample window at a requested timestamp.

```python
def synchronize(
    mode: str,
    target_ns: int,
    samples: list[tuple[Stamp, float]],
) -> float | None: ...
```

[View source](https://github.com/johnhenning/robotics-core/blob/21690c4446b5eda665f9e5c306259e9a24169351/src/robotics_core/methods.py#L14)

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/robotics-core/blob/21690c4446b5eda665f9e5c306259e9a24169351/src/robotics_core/methods.py#L70)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-core/blob/21690c4446b5eda665f9e5c306259e9a24169351/src/robotics_core/methods.py#L80)

## `robotics_core.timing`

Observation time and freshness within a single clock domain.

### `Stamp`

```python
@dataclass(frozen=True, slots=True)
class Stamp:
    frame: str
    clock: str
    acquired_ns: int
    available_ns: int
    def usable(self, now_ns: int, clock: str, max_age_ns: int) -> bool: ...
```

[View source](https://github.com/johnhenning/robotics-core/blob/21690c4446b5eda665f9e5c306259e9a24169351/src/robotics_core/timing.py#L12)

## `robotics_core.transport`

Optional native, in-process transport for one ordered frame and clock domain.

### `Message`

```python
@dataclass(frozen=True, slots=True)
class Message:
    sequence: int
    stamp: Stamp
    payload: bytes
```

[View source](https://github.com/johnhenning/robotics-core/blob/21690c4446b5eda665f9e5c306259e9a24169351/src/robotics_core/transport.py#L19)

### `Channel`

Bounded channel. Latest mode uses one slot. Closing permits draining.

```python
@dataclass(frozen=True, slots=True, eq=False, kw_only=True)
class Channel:
    frame: str
    clock: str
    capacity: int
    policy: Literal['fifo', 'latest']
    max_age_ns: int
    max_payload_bytes: int
    # Return False on FIFO saturation. Sequence advances on acceptance only.
    def send(self, sequence: int, stamp: Stamp, payload: bytes) -> bool: ...
    # Consume the first available fresh message. Expire by acquisition age.
    def receive(self, now_ns: int, clock: str) -> Message | None: ...
    def stats(self) -> dict[str, int]: ...
    # Atomic delivered count and last/peak age and wait in channel-clock ns.
    def timing(self) -> dict[str, int]: ...
    def close(self) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-core/blob/21690c4446b5eda665f9e5c306259e9a24169351/src/robotics_core/transport.py#L32)

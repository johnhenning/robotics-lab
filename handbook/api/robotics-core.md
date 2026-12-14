# robotics-core

Timestamp observations and transport messages.

[All packages](index.md) · [Source at `74552bbdb0`](https://github.com/johnhenning/robotics-core/tree/74552bbdb04e20052bd4814557873ff081c6f3e2/src)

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

[View source](https://github.com/johnhenning/robotics-core/blob/74552bbdb04e20052bd4814557873ff081c6f3e2/src/robotics_core/timing.py#L12)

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

[View source](https://github.com/johnhenning/robotics-core/blob/74552bbdb04e20052bd4814557873ff081c6f3e2/src/robotics_core/transport.py#L19)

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

[View source](https://github.com/johnhenning/robotics-core/blob/74552bbdb04e20052bd4814557873ff081c6f3e2/src/robotics_core/transport.py#L32)

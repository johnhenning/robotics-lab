# reasoning-lab

Select task actions and recovery behavior.

[All packages](index.md) · [Source at `f43ee4c8de`](https://github.com/johnhenning/reasoning-lab/tree/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src)

## `reasoning_lab.behavior`

Reactive navigation trees over observations from a single simulated episode.

### `Facts`

```python
@dataclass(frozen=True, slots=True)
class Facts:
    localized: bool
    blocked: bool | None
    arrived: bool
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L11)

### `Result`

```python
@dataclass(frozen=True, slots=True)
class Result:
    status: Status
    action: str = ''
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L18)

### `sequence`

Visit children until failure or running. Recheck from the first child each tick.

```python
def sequence(*children: Node) -> Node: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L42)

### `selector`

Visit alternatives until success or running.

```python
def selector(*children: Node) -> Node: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L47)

### `condition`

```python
def condition(test: Callable[[Facts], bool]) -> Node: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L52)

### `request`

```python
def request(action: str) -> Node: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L56)

### `decide`

Evaluate the default navigation tree for one unfinished goal.

```python
def decide(*, localized: bool, blocked: bool | None) -> str: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L73)

### `Transition`

```python
@dataclass(frozen=True, slots=True)
class Transition:
    stamp_ns: int
    previous_action: str | None
    action: str
    target: str
    next_target: str | None
    status: Status
    recovery_ticks: int
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L79)

### `NavigationTask`

Sequence named goals. A recovery budget counts consecutive non-progress ticks.

```python
class NavigationTask:
    def __init__(
        self,
        goals: Sequence[str],
        *,
        max_recovery_ticks: int=60,
        tree: Node=NAVIGATION,
    ) -> None: ...
    def reset(self) -> None: ...
    @property
    def target(self) -> str | None: ...
    def tick(
        self,
        stamp_ns: int,
        *,
        localized: bool,
        blocked: bool | None,
        reached: str | None=None,
        cancel: bool=False,
    ) -> Transition: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/behavior.py#L89)

## `reasoning_lab.methods`

Compare task recovery policies on a seeded sequence of simulated blockages.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/methods.py#L79)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/f43ee4c8dee24b5b7a815054e23e8ecd908ba738/src/reasoning_lab/methods.py#L89)

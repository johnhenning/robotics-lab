# reasoning-lab

Select task actions and recovery behavior.

[All packages](index.md) · [Source at `8de4d82069`](https://github.com/johnhenning/reasoning-lab/tree/8de4d82069f5662e625cb05748392e817ce3b354/src)

## `reasoning_lab`

Task decisions for the corridor scenario.

### `decide`

```python
def decide(*, localized: bool, blocked: bool | None) -> str: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/__init__.py#L8)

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

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/behavior.py#L11)

### `Result`

```python
@dataclass(frozen=True, slots=True)
class Result:
    status: Status
    action: str = ''
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/behavior.py#L18)

### `sequence`

Visit children until failure or running. Recheck from the first child each tick.

```python
def sequence(*children: Node) -> Node: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/behavior.py#L42)

### `selector`

Visit alternatives until success or running.

```python
def selector(*children: Node) -> Node: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/behavior.py#L47)

### `condition`

```python
def condition(test: Callable[[Facts], bool]) -> Node: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/behavior.py#L52)

### `request`

```python
def request(action: str) -> Node: ...
```

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/behavior.py#L56)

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

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/behavior.py#L74)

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

[View source](https://github.com/johnhenning/reasoning-lab/blob/8de4d82069f5662e625cb05748392e817ce3b354/src/reasoning_lab/behavior.py#L84)

# robotics-lab

Compose navigation scenarios and assess experiments.

[All packages](index.md) · [Source at `5a4677eab3`](https://github.com/johnhenning/robotics-lab/tree/5a4677eab303e73fef11aeac86ba24528ce312b5/src)

## `robotics_lab`

Robotics experiment coordination.

### `timeline`

Check elapsed sensor times and count frames.

```python
def timeline(times: Iterable[float]) -> int: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/5a4677eab303e73fef11aeac86ba24528ce312b5/src/robotics_lab/__init__.py#L7)

## `robotics_lab.assessment`

Evaluation for the scripted crossing fixture, run only after inference.

### `assess`

Pick one first-frame ID, never rematch it and keep the full denominator.

```python
def assess(frames: Sequence[dict[str, Any]]) -> dict[str, float]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/5a4677eab303e73fef11aeac86ba24528ce312b5/src/robotics_lab/assessment.py#L10)

## `robotics_lab.gateway`

Build a private landing page and loopback Caddy routes from one file per app.

### `build`

```python
def build(root: Path) -> tuple[str, str]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/5a4677eab303e73fef11aeac86ba24528ce312b5/src/robotics_lab/gateway.py#L12)

### `apply`

```python
def apply(root: Path, initial: bool) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/5a4677eab303e73fef11aeac86ba24528ce312b5/src/robotics_lab/gateway.py#L101)

## `robotics_lab.navigation`

Local route decisions for a fixed-heading planar cart, using estimates only.

### `Object`

```python
@dataclass(frozen=True)
class Object:
    identity: int
    xy: tuple[float, float]
    future: tuple[tuple[float, float], ...]
    moving: bool
```

[View source](https://github.com/johnhenning/robotics-lab/blob/5a4677eab303e73fef11aeac86ba24528ce312b5/src/robotics_lab/navigation.py#L8)

### `Route`

```python
@dataclass(frozen=True)
class Route:
    decision: str
    waypoint: tuple[float, float]
    hazard: int | None = None
```

[View source](https://github.com/johnhenning/robotics-lab/blob/5a4677eab303e73fef11aeac86ba24528ce312b5/src/robotics_lab/navigation.py#L16)

### `Planner`

Keep a stationary obstruction in memory while passing it.

```python
class Planner:
    def __init__(self, *, pass_memory: bool=False) -> None: ...
    def plan(
        self,
        xy: tuple[float, float],
        goal: tuple[float, float],
        objects: list[Object],
        margin: float,
    ) -> Route: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/5a4677eab303e73fef11aeac86ba24528ce312b5/src/robotics_lab/navigation.py#L22)

### `limit`

```python
def limit(vx: float, vy: float, maximum: float=1.05) -> tuple[float, float]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/5a4677eab303e73fef11aeac86ba24528ce312b5/src/robotics_lab/navigation.py#L87)

# robotics-lab

Compose navigation scenarios and assess experiments.

[All packages](index.md) · [Source at `b90173b049`](https://github.com/johnhenning/robotics-lab/tree/b90173b04966a1cb33d0a94428fb9820511574a4/src)

## `robotics_lab.artifacts`

Portable trial and navigation records with exact stored frame lookup.

### `summary`

```python
def summary(record: Record) -> Record: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/artifacts.py#L12)

### `save`

```python
def save(record: Record, root: Path) -> Record: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/artifacts.py#L32)

### `read`

```python
def read(value: str, root: Path) -> Record: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/artifacts.py#L44)

### `replay`

```python
def replay(record: Record, frame: int | None) -> Record: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/artifacts.py#L80)

### `compare`

```python
def compare(records: list[Record]) -> Record: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/artifacts.py#L90)

## `robotics_lab.assessment`

Evaluation for the scripted crossing fixture, run only after inference.

### `assess`

Pick one first-frame ID, never rematch it and keep the full denominator.

```python
def assess(frames: Sequence[dict[str, Any]]) -> dict[str, float]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/assessment.py#L10)

## `robotics_lab.catalog`

Allowlisted in-process providers for Studio, with isolated checkout fallback for CLI.

### `installed`

Expose only installed built-ins. Never accept import names from a browser.

```python
def installed(only: str | None=None) -> dict[str, list[Method]]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/catalog.py#L32)

### `describe`

Include unavailable packages explicitly in a partial checkout.

```python
def describe() -> Record: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/catalog.py#L89)

### `trial`

```python
def trial(
    package: str,
    names: list[str],
    seed: int,
    config: Record,
    repeats: int,
) -> Record: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/catalog.py#L108)

## `robotics_lab.cli`

Local experiment commands. All simulations use the existing warehouse runner.

### `main`

```python
def main(argv: Sequence[str] | None=None) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/cli.py#L75)

## `robotics_lab.gateway`

Build a private landing page and loopback Caddy routes from one file per app.

### `build`

```python
def build(root: Path) -> tuple[str, str]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/gateway.py#L13)

### `apply`

```python
def apply(root: Path, initial: bool) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/gateway.py#L114)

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

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/navigation.py#L8)

### `Route`

```python
@dataclass(frozen=True)
class Route:
    decision: str
    waypoint: tuple[float, float]
    hazard: int | None = None
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/navigation.py#L16)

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

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/navigation.py#L22)

### `limit`

```python
def limit(vx: float, vy: float, maximum: float=1.05) -> tuple[float, float]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/navigation.py#L87)

## `robotics_lab.timing`

Experiment timestamp validation and preview sampling in seconds.

### `timeline`

Check elapsed sensor times and count frames.

```python
def timeline(times: Iterable[float]) -> int: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/timing.py#L11)

### `nearest`

Clamp to the bounds of a sorted track and choose the earlier sample on a tie.

```python
def nearest(times: Sequence[float], t: float) -> int: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/timing.py#L25)

### `Timeline`

```python
@dataclass(frozen=True)
class Timeline:
    start: float
    count: int
    def __iter__(self) -> Iterator[float]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/timing.py#L36)

### `preview_timeline`

Sample the common interval from its start, including the last complete step.

```python
def preview_timeline(*tracks: Sequence[float]) -> Timeline: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/timing.py#L45)

## `robotics_lab.warehouse`

Run one existing closed-loop simulation from a trusted editable stack checkout.

### `simulate`

Return one complete navigation.trial log. Requires the sibling repositories.

```python
def simulate(options: dict[str, Any]) -> dict[str, Any]: ...
```

[View source](https://github.com/johnhenning/robotics-lab/blob/b90173b04966a1cb33d0a94428fb9820511574a4/src/robotics_lab/warehouse.py#L78)

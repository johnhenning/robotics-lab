# robotics-viz

Record geometry and serve interactive simulations.

[All packages](index.md) · [Source at `8a269d0506`](https://github.com/johnhenning/robotics-viz/tree/8a269d0506767f2242b020547ab8f1526d3ba69c/src)

## `robotics_viz.recording`

Streaming Rerun sink for time-stamped robot telemetry.

### `Recording`

```python
class Recording:
    def __init__(self, path: Path) -> None: ...
    def time(self, seconds: float) -> None: ...
    def points(
        self,
        name: str,
        xyz: np.ndarray,
        color: tuple[int, int, int],
        radius: float=0.025,
        *,
        static: bool=False,
    ) -> None: ...
    def lines(
        self,
        name: str,
        lines: np.ndarray,
        radii: np.ndarray | float,
        color: tuple[int, int, int],
        *,
        static: bool=False,
    ) -> None: ...
    # Remove one temporal world entity, preserving its children.
    def clear(self, name: str) -> None: ...
    # Replace the XY Gaussian contours at name, clearing an empty batch.
    def ellipses(
        self,
        name: str,
        centers: np.ndarray,
        covariances: np.ndarray,
        color: tuple[int, int, int],
        *,
        level: float=0.95,
        z: float=0.0,
    ) -> None: ...
    # Show a mean heading and a central yaw interval. Variance is in rad².
    def heading(
        self,
        name: str,
        pose: np.ndarray,
        variance: float,
        color: tuple[int, int, int],
        *,
        length: float=0.8,
        level: float=0.95,
        z: float=0.0,
    ) -> None: ...
    def pose(self, name: str, matrix: np.ndarray) -> None: ...
    def scalar(self, name: str, value: float) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/recording.py#L13)

### `record`

Never overwrite another trial. Disconnect even on a policy exception.

```python
def record(path: Path) -> Generator[Recording, None, None]: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/recording.py#L99)

## `robotics_viz.studio`

Loopback simulation viewer. A trusted Serve proxy owns remote user identity.

### `Episode`

```python
class Episode(Protocol):
    def step(self) -> Record: ...
    def close(self) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/studio.py#L28)

### `encode`

```python
def encode(obj: object) -> bytes: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/studio.py#L33)

### `Library`

Expose only explicit imports and user snapshots from a dedicated directory.

```python
class Library:
    def __init__(self, root: Path) -> None: ...
    def read(self, key: str) -> Record: ...
    def catalog(self) -> list[Record]: ...
    def save(
        self,
        mode: str,
        seed: int,
        frames: list[Record],
        source: str,
        options: Record | None=None,
    ) -> Record: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/studio.py#L37)

### `Session`

One shared simulation clock. Replays remain entirely in the browser.

```python
class Session:
    def __init__(
        self,
        factory: Callable[[str, int], Episode],
        library: Library,
        targets: dict[str, Target] | None=None,
        policies: list[str] | None=None,
    ) -> None: ...
    def reset(
        self,
        mode: str,
        seed: int,
        target: str | None=None,
        options: Record | None=None,
    ) -> None: ...
    def advance(self, due: float | None=None) -> None: ...
    def state(self) -> Record: ...
    def command(self, req: Record) -> Record: ...
    def clock(self) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/studio.py#L109)

### `server`

```python
def server(
    session: Session,
    port: int,
    *,
    origin: str='',
    login: str='',
    previews: Path | None=None,
) -> ThreadingHTTPServer: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/studio.py#L333)

### `serve`

```python
def serve(
    factory: Callable[[str, int], Episode],
    root: Path,
    port: int=8788,
    *,
    origin: str='',
    login: str='',
    targets: dict[str, Target] | None=None,
    previews: Path | None=None,
    policies: list[str] | None=None,
) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/studio.py#L557)

## `robotics_viz.uncertainty`

Geometry for Gaussian marginals in an XY plane, independent of Rerun.

### `ellipse_lines`

Return one closed (65, 3) strip per position marginal.

```python
def ellipse_lines(
    centers: np.ndarray,
    covariances: np.ndarray,
    *,
    level: float,
    z: float,
) -> np.ndarray: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/uncertainty.py#L37)

### `heading_lines`

Draw the marginal yaw interval and the mean ray as one planar strip.

```python
def heading_lines(
    pose: np.ndarray,
    variance: float,
    *,
    length: float,
    level: float,
    z: float,
) -> np.ndarray: ...
```

[View source](https://github.com/johnhenning/robotics-viz/blob/8a269d0506767f2242b020547ab8f1526d3ba69c/src/robotics_viz/uncertainty.py#L69)

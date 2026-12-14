# perception-lab

Project depth, track objects and map occupancy.

[All packages](index.md) · [Source at `149b3b5362`](https://github.com/johnhenning/perception-lab/tree/149b3b53624c205702194083a016dd883dcb514a/src)

## `perception_lab.methods`

Paired synthetic sweeps of two nearby planar object faces.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/methods.py#L80)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/methods.py#L92)

## `perception_lab.occupancy`

Planar evidence map for one fixed world frame.

### `OccupancyGrid`

Fuse one sweep per update. Cell indices increase along world X and Y.

```python
class OccupancyGrid:
    def __init__(
        self,
        *,
        width: int=52,
        height: int=27,
        resolution: float=0.2,
        origin: Point=(-0.2, -2.7),
        decay: float=0.96,
    ) -> None: ...
    # Trace world-space returns from the estimated acquisition pose.
    def update(self, sensor: Point, endpoints: Iterable[Point]) -> None: ...
    # Return the probability in the containing cell (unknown = 0.5).
    def probability(self, point: Point) -> float: ...
    # Return cell centres and probabilities at or above threshold, in row order.
    def occupied(self, threshold: float=0.7) -> list[tuple[float, float, float]]: ...
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/occupancy.py#L9)

## `perception_lab.planar`

Planar scan coordinates and sensor-frame clearance in metres.

### `clearance`

Find the nearest forward hit within the inclusive lateral bounds.

```python
def clearance(points: Iterable[Point], half_width: float) -> float | None: ...
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/planar.py#L10)

## `perception_lab.rgbd`

Registered RGB-D backprojection in the optical camera frame.

### `Intrinsics`

Pinhole focal lengths and principal point in native image pixels.

```python
@dataclass(frozen=True, slots=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/rgbd.py#L11)

### `PointCloud`

Aligned rows of XYZ metres, RGB bytes and source (column, row) pixels.

```python
@dataclass(frozen=True, slots=True, eq=False)
class PointCloud:
    xyz: NDArray[np.float32]
    rgb: NDArray[np.uint8]
    uv: NDArray[np.intp]
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/rgbd.py#L27)

### `backproject`

Sample aligned depth and RGB, with X right, Y down and Z forward.

```python
def backproject(
    depth: ArrayLike,
    rgb: ArrayLike,
    intrinsics: Intrinsics,
    *,
    units_per_meter: float=1.0,
    stride: int=1,
    max_depth_m: float | None=None,
) -> PointCloud: ...
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/rgbd.py#L35)

## `perception_lab.segmentation`

Extract compact clusters from one ordered scan at its acquisition pose.

### `Cluster`

Visible geometry only. Radius bounds the observed points.

```python
@dataclass(frozen=True, slots=True)
class Cluster:
    position: Point
    radius: float
    hits: int
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/segmentation.py#L11)

### `Segmenter`

Split ordered returns at Euclidean gaps and reject noncompact groups.

```python
@dataclass(frozen=True, slots=True)
class Segmenter:
    gap_m: float = 0.35
    min_hits: int = 3
    max_extent_m: float = 1.5
    beam_factor: float = 1.4
    noise_m: float = 0.02
    # Transform local XY hits by world-from-sensor (x, y, yaw radians).
    def segment(
        self,
        points: Iterable[Point],
        pose: Pose=(0.0, 0.0, 0.0),
    ) -> tuple[Cluster, ...]: ...
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/segmentation.py#L20)

## `perception_lab.tracking`

Causal association and velocity filtering for a stream of planar scans.

### `Track`

```python
@dataclass(frozen=True, slots=True)
class Track:
    track_id: int
    stamp_ns: int
    position: Point
    velocity: Point | None
    radius: float
    hits: int
    # The tracker never emits extrapolated positions.
    @property
    def observed(self) -> bool: ...
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/tracking.py#L14)

### `ScanTracker`

One ordered stream. Predict for matching, publish only fresh observations.

```python
class ScanTracker:
    def __init__(
        self,
        *,
        segmenter: Segmenter=Segmenter(),
        gate_m: float=0.5,
        ttl_ns: int=500000000,
        velocity_tau_s: float=0.15,
    ) -> None: ...
    # Advance one scan, optionally checking delivery age in the same clock.
    def update(
        self,
        stamp_ns: int,
        points: Iterable[Point],
        pose: Pose=(0.0, 0.0, 0.0),
        *,
        now_ns: int | None=None,
    ) -> tuple[Track, ...]: ...
```

[View source](https://github.com/johnhenning/perception-lab/blob/149b3b53624c205702194083a016dd883dcb514a/src/perception_lab/tracking.py#L28)

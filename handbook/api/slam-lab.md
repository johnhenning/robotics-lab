# slam-lab

Estimate motion and evaluate trajectories.

[All packages](index.md) · [Source at `12b33c38aa`](https://github.com/johnhenning/slam-lab/tree/12b33c38aa9d28c5c93239ad242080294d5e5b62/src)

Selected interfaces for sensor input, tracking, replay and evaluation.

## `slam_lab.approaches`

Adapters keep implementation-specific lifecycle out of experiment runners.

### `AmberApproach`

Reuse preloaded geometry models; create fresh SLAM state for every trial.

```python
class AmberApproach:
    def __init__(
        self,
        output: Path,
        frontend: GeometryModel,
        backend: GeometryModel,
        config: SlamConfig,
        asynchronous: bool=True,
        max_pending_windows: int=2,
    ) -> None: ...
    def push(self, frame: Frame) -> None: ...
    def finish(self) -> Trajectory: ...
    def close(self) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/approaches.py#L13)

## `slam_lab.evaluation`

Trajectory metrics with explicit alignment and timestamp semantics.

### `read_tum`

```python
def read_tum(path: PathLike) -> tuple[Array, Array]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/evaluation.py#L15)

### `write_tum`

```python
def write_tum(path: PathLike, timestamps: ArrayLike, poses: Array) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/evaluation.py#L29)

### `associate`

Greedy smallest-time-difference, one-to-one association within tolerance.

```python
def associate(
    reference: Array,
    estimated: Array,
    tolerance: float=0.02,
) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/evaluation.py#L40)

### `align_trajectory`

```python
def align_trajectory(
    estimated: Array,
    reference: Array,
    mode: str='sim3',
) -> tuple[Array, Sim3]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/evaluation.py#L63)

### `error_auc`

Exact integral of empirical recall on [0,threshold], normalized to [0,1].

```python
def error_auc(errors: ArrayLike, threshold: float) -> float: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/evaluation.py#L74)

### `relative_pose_errors`

```python
def relative_pose_errors(
    estimated: Array,
    reference: Array,
    delta: int=1,
) -> tuple[Array, Array]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/evaluation.py#L81)

### `window_auc`

Our protocol: each reference-distance window is independently Sim3-aligned.

```python
def window_auc(
    estimated: Array,
    reference: Array,
    length: float,
    ratio: float=0.05,
) -> WindowAuc: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/evaluation.py#L92)

### `evaluate`

```python
def evaluate(
    reference_path: PathLike,
    estimated_path: PathLike,
    alignment: str='sim3',
    tolerance: float=0.02,
    delta: int=1,
) -> TrajectoryMetrics: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/evaluation.py#L120)

## `slam_lab.experiments`

Method-neutral RGB replay boundary; ground truth stays in the evaluator.

### `Trajectory`

Camera-to-world rigid poses at original input timestamps, in input order.

```python
@dataclass
class Trajectory:
    timestamps: Array
    poses: Array
    def validate(self, input_times: Array) -> None: ...
    # Validate sparse outputs, including complete loss, without an alignment minimum.
    def validate_samples(self, input_times: Array) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/experiments.py#L25)

### `SlamApproach`

In-process RGB-only approach. finish drains workers; close always cleans up.

```python
class SlamApproach(Protocol):
    def push(self, frame: Frame) -> None: ...
    def finish(self) -> Trajectory: ...
    def close(self) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/experiments.py#L55)

### `run_experiment`

Run one isolated experiment directory using the existing TUM evaluator.

```python
def run_experiment(
    directory: Path,
    output: Path,
    factory: Callable[[Path], SlamApproach],
    *,
    approach: str,
    revision: str,
    config: JsonObject,
    stride: int=10,
    max_frames: int | None=None,
    environment: JsonObject | None=None,
) -> JsonObject: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/experiments.py#L69)

## `slam_lab.inertial`

Float64 inertial reference. Local right attitude errors, world position and velocity.

### `right_jacobian`

```python
def right_jacobian(phi: Array) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L15)

### `vector`

```python
def vector(x: Array) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L27)

### `covariance`

```python
def covariance(p: Array, n: int) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L33)

### `State`

```python
@dataclass(frozen=True)
class State:
    p: Array = field(default_factory=lambda: np.zeros(3))
    v: Array = field(default_factory=lambda: np.zeros(3))
    R: Array = field(default_factory=lambda: np.eye(3))
    bg: Array = field(default_factory=lambda: np.zeros(3))
    ba: Array = field(default_factory=lambda: np.zeros(3))
    def inject(self, dx: Array) -> 'State': ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L45)

### `Noise`

Continuous standard deviations per sqrt(Hz), then bias random walks.

```python
@dataclass(frozen=True)
class Noise:
    gyro: float
    accel: float
    gyro_walk: float
    accel_walk: float
    def variances(self) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L74)

### `propagate`

Constant world acceleration over dt using the start attitude. Returns state, F, Q.

```python
def propagate(
    state: State,
    imu: Imu,
    dt: float,
    noise: Noise,
    gravity: Array,
) -> tuple[State, Array, Array]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L89)

### `Delta`

```python
@dataclass(frozen=True)
class Delta:
    duration: float
    local: State
    covariance: Array
    bias_jacobian: Array
    def apply(self, start: State, gravity: Array) -> State: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L120)

### `preintegrate`

```python
def preintegrate(
    samples: Iterable[tuple[float, Imu]],
    noise: Noise,
    bg: Array,
    ba: Array,
) -> Delta: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L139)

### `consistency`

NEES or NIS and central chi-square interval membership on a supplied observable subspace.

```python
def consistency(
    residual: Array,
    p: Array,
    level: float=0.95,
) -> tuple[float, bool]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L154)

### `ErrorStateFilter`

```python
class ErrorStateFilter:
    def __init__(
        self,
        state: State,
        p: Array,
        noise: Noise,
        gravity: Array,
    ) -> None: ...
    def predict(self, imu: Imu, dt: float) -> None: ...
    # ENU fix with optional body-frame antenna offset and squared Mahalanobis gate.
    def update_position(
        self,
        position: Array,
        r: Array,
        *,
        gate: float | None=None,
        lever_arm: Array | None=None,
    ) -> tuple[float, bool]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/inertial.py#L169)

## `slam_lab.lidar_replay`

Import saved LiDAR-inertial estimates and deskew scans in calibrated coordinates.

### `read_body_trajectory`

Read native scan-end poses in the body frame. No inferred online/final status.

```python
def read_body_trajectory(
    path: Path,
    method: Literal['voxel-slam', '2fast2lamaa'],
) -> Trajectory: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/lidar_replay.py#L15)

### `deskew`

Transform each point into scan-start LiDAR using estimated motion knots only.

```python
def deskew(
    scan: Lidar,
    calibration: Calibration,
    knot_offsets_ns: Array,
    world_from_body: Array,
) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/lidar_replay.py#L50)

## `slam_lab.map_reuse`

Evaluate a query against a frozen map, without fitting any query transform.

### `LocalizationScore`

```python
@dataclass(frozen=True)
class LocalizationScore:
    inputs: int
    estimates: int
    coverage: float
    recall: float
    translation_rmse_m: float | None
    rotation_rmse_deg: float | None
    confident_false_fixes: int | None
    sustained_fix_s: float | None
    longest_outage_s: float
    longest_outage_samples: int
    pose_age_p95_s: float | None
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/map_reuse.py#L13)

### `score_query`

Use one reference per query input. Both streams must use the frozen map frame.

```python
def score_query(
    reference: Trajectory,
    estimates: Trajectory,
    *,
    translation_m: float,
    rotation_deg: float,
    consecutive: int=3,
    confident: Array | None=None,
    available_s: Array | None=None,
) -> LocalizationScore: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/map_reuse.py#L27)

## `slam_lab.methods.baselines`

Synthetic ENU localization comparisons independent of dataset replay.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/methods/baselines.py#L79)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/methods/baselines.py#L87)

## `slam_lab.methods.registry`

Explicit method discovery. Only user-selected Python providers are imported.

### `Method`

A versioned factory bound to an input and scoring protocol.

```python
@dataclass(frozen=True)
class Method:
    name: str
    revision: str
    profile: Profile
    factory: Factory
    stride: int = 1
    requires: tuple[str, ...] = ()
    imu_noise: bool = False
    assets: Callable[[JsonObject], tuple[Path, ...]] | None = None
    min_camera_frames: int = 3
    def describe(self) -> JsonObject: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/methods/registry.py#L20)

### `Registry`

An independent catalog per experiment or CLI invocation.

```python
class Registry:
    def __init__(self) -> None: ...
    def register(self, method: Method) -> None: ...
    # Invoke a trusted zero-argument provider from an installed module.
    def load(self, provider: str) -> None: ...
    def get(self, name: str) -> Method: ...
    def describe(self) -> list[JsonObject]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/methods/registry.py#L58)

### `source_revision`

Content identity works in both a wheel and a checkout.

```python
def source_revision() -> str: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/methods/registry.py#L89)

### `builtins`

List local and externally provisioned methods without loading weights.

```python
def builtins() -> Registry: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/methods/registry.py#L99)

## `slam_lab.methods.runner`

Bind a selected method to an existing replay protocol.

### `replay`

Run one fresh instance. Only calibration and method options reach the factory.

```python
def replay(
    method: Method,
    data: Path,
    output: Path,
    *,
    config: JsonObject | None=None,
    stride: int | None=None,
    max_frames: int | None=None,
) -> JsonObject: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/methods/runner.py#L16)

## `slam_lab.modalities`

### `stereo_depth`

Inputs must be rectified; baseline >0 meters, fx in input pixels.

```python
def stereo_depth(
    left: Array,
    right: Array,
    fx: float,
    baseline: float,
    disparities: int=128,
) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/modalities.py#L10)

### `icp`

Trimmed point-to-point ICP, source -> target; already camera-registered.

```python
def icp(
    source: Array,
    target: Array,
    initial: Sim3 | None=None,
    max_distance: float=0.5,
    iterations: int=30,
) -> tuple[Sim3, float, float]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/modalities.py#L37)

### `voxel_overlap`

```python
def voxel_overlap(a: Array, b: Array, size: float) -> float: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/modalities.py#L68)

### `project_lidar_depth`

Z-buffer camera-frame LiDAR into registered optical-axis depth in meters.

```python
def project_lidar_depth(
    points: Array,
    intrinsics: Array,
    image_size: tuple[int, int],
) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/modalities.py#L79)

## `slam_lab.rgbd`

Metric RGB-D odometry by fitting the motion of tracked 3D points.

### `RGBDOdometry`

One calibrated stream. Anchor on the last successful pose across losses.

```python
class RGBDOdometry:
    def __init__(self, rig: Rig) -> None: ...
    def push(self, packet: Packet) -> None: ...
    def finish(self) -> Trajectory: ...
    def close(self) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/rgbd.py#L48)

## `slam_lab.rgbd_gaps`

Deterministic depth outages and time coverage of observed RGB-D poses.

### `depth_outages`

Blank the first width depth frames in each period of associated pairs.

```python
def depth_outages(count: int, width: int, period: int) -> Array: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/rgbd_gaps.py#L8)

### `pose_gaps`

Summarize missing samples including both ends of the original stream.

```python
def pose_gaps(times: Array, present: Array) -> JsonObject: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/rgbd_gaps.py#L15)

## `slam_lab.runtime`

Streaming API and bounded asynchronous capture.

### `TrackingResult`

```python
@dataclass
class TrackingResult:
    frame_id: int
    timestamp: float
    pose: Array
    confidence: float
    latency_ms: float
    backend_pending: bool
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/runtime.py#L31)

### `SlamSystem`

Tracking, local reconstruction, and graph processing form a bounded pipeline.

```python
class SlamSystem:
    def __init__(
        self,
        frontend_model: GeometryModel,
        backend_model: GeometryModel,
        directory: PathLike,
        config: SlamConfig | None=None,
        asynchronous: bool=True,
        max_pending_windows: int=2,
        *,
        backend_factory: Callable[[GeometryModel, Path, SlamConfig], HierarchicalBackend]=HierarchicalBackend,
    ) -> None: ...
    # Oldest outstanding correction, retained for API compatibility.
    @property
    def pending(self) -> Future[BackendUpdate] | None: ...
    def push(self, frame: Frame) -> TrackingResult: ...
    def close(self) -> None: ...
    def trajectory(self) -> Array: ...
    def statistics(self) -> RunStatistics: ...
    def __enter__(self) -> SlamSystem: ...
    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/runtime.py#L40)

### `LatestFrameCapture`

A capacity-one queue trades frame completeness for bounded capture age.

```python
class LatestFrameCapture:
    def __init__(self, source: str | int) -> None: ...
    def __iter__(self) -> Iterator[tuple[float, Array]]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/runtime.py#L260)

## `slam_lab.sensor_experiment`

One calibrated replay per fresh process. Observations never contain reference poses.

### `run_sensors`

Evaluate world-from-anchor poses. Setup and reference evaluation are outside replay.

```python
def run_sensors(
    output: Path,
    rig: Rig,
    streams: Mapping[str, Iterable[Packet]],
    factory: Callable[[Path, Rig], SensorApproach],
    reference: Callable[[], tuple[Array, Array]],
    *,
    anchor: str,
    supported: set[Kind],
    required: set[Kind],
    sequence: str,
    approach: str,
    revision: str,
    config: JsonObject,
    environment: JsonObject,
    alignment: str='se3',
) -> JsonObject: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensor_experiment.py#L20)

## `slam_lab.sensors`

Calibrated, asynchronous observations. T_body_sensor maps sensor to body.

### `Calibration`

```python
@dataclass(frozen=True)
class Calibration:
    kind: Kind
    body_from_sensor: Array
    clock: str
    offset_ns: int
    intrinsics: Array | None = None
    size: tuple[int, int] | None = None
    right: Calibration | None = None
    distortion: tuple[float, ...] = ()
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L20)

### `RGB`

```python
@dataclass(frozen=True)
class RGB:
    image: Array
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L75)

### `RGBD`

Registered RGB and optical depth in metres, zero for missing returns.

```python
@dataclass(frozen=True)
class RGBD:
    image: Array
    depth: Array
    depth_stamp_ns: int
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L80)

### `Stereo`

```python
@dataclass(frozen=True)
class Stereo:
    left: Array
    right: Array
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L89)

### `Imu`

```python
@dataclass(frozen=True)
class Imu:
    gyro: Array
    accel: Array
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L95)

### `Lidar`

```python
@dataclass(frozen=True)
class Lidar:
    xyz: Array
    offsets_ns: Array
    rings: Array | None = None
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L101)

### `Gnss`

```python
@dataclass(frozen=True)
class Gnss:
    enu: Array
    covariance: Array
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L108)

### `Events`

```python
@dataclass(frozen=True)
class Events:
    xy: Array
    polarity: Array
    offsets_ns: Array
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L114)

### `Packet`

```python
@dataclass(frozen=True)
class Packet:
    sensor: str
    stamp_ns: int
    value: Observation
    def time_ns(self, rig: Rig) -> int: ...
    def validate(self, rig: Rig) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L125)

### `SensorApproach`

```python
class SensorApproach(Protocol):
    def push(self, packet: Packet) -> None: ...
    def finish(self) -> Trajectory: ...
    def close(self) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L207)

### `replay`

Merge by corrected packet start, then IMU first, then sensor ID. Never interpolate.

```python
def replay(
    rig: Rig,
    streams: Mapping[str, Iterable[Packet]],
    supported: set[Kind],
    required: set[Kind],
) -> Iterator[Packet]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L213)

### `RGBBridge`

Send calibrated packets to an existing RGB-only implementation.

```python
class RGBBridge:
    def __init__(self, rig: Rig, method: SlamApproach) -> None: ...
    @property
    def online(self) -> Trajectory | None: ...
    @property
    def diagnostics(self) -> JsonObject: ...
    def push(self, packet: Packet) -> None: ...
    def finish(self) -> Trajectory: ...
    def close(self) -> None: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/sensors.py#L237)

## `slam_lab.streams.tum`

Registered TUM Freiburg 1 RGB-D stream for calibrated sensor replay.

### `TumRGBD`

Associate RGB and depth once, then decode selected pairs on each replay.

```python
class TumRGBD:
    def __init__(
        self,
        directory: Path,
        *,
        max_frames: int | None=None,
        stride: int=1,
        drop_depth: int=0,
        period: int=30,
    ) -> None: ...
    # Yield RGB-stamped camera packets with separate depth acquisition times.
    def packets(self) -> Iterator[Packet]: ...
    # Read the full reference trajectory only on explicit evaluator request.
    def reference(self) -> tuple[Array, Array]: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/streams/tum.py#L19)

## `slam_lab.types`

Public model boundary: explicit data ownership, units and shape contracts.

### `Frame`

One processed capture. The caller must not mutate buffers after push.

```python
@dataclass
class Frame:
    index: int
    timestamp: float
    rgb: Array
    depth: Array | None = None
    intrinsics: Array | None = None
    lidar: Array | None = None
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/types.py#L13)

### `Reconstruction`

Predictions in input-frame order and one shared local coordinate frame.

```python
@dataclass
class Reconstruction:
    poses: Array
    depth: Array
    confidence: Array
    intrinsics: Array
    # Reject malformed predictions at the boundary rather than in geometry.
    def validate(self, n: int) -> 'Reconstruction': ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/types.py#L25)

### `GeometryModel`

```python
class GeometryModel(Protocol):
    def reconstruct(
        self,
        frames: Sequence[Frame],
        reference: int=0,
    ) -> Reconstruction: ...
```

[View source](https://github.com/johnhenning/slam-lab/blob/12b33c38aa9d28c5c93239ad242080294d5e5b62/src/slam_lab/types.py#L61)

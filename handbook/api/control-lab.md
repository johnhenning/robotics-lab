# control-lab

Track targets and simulate differential drive.

[All packages](index.md) · [Source at `d10c3093e9`](https://github.com/johnhenning/control-lab/tree/d10c3093e957cd41856d7b8095d4c78d6084ed01/src)

## `control_lab.drive`

Deterministic differential-drive kinematics and planar pure pursuit.

### `Pose`

```python
@dataclass(frozen=True, slots=True)
class Pose:
    x: float
    y: float
    yaw: float
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/drive.py#L17)

### `DifferentialDrive`

No-slip axle midpoint model. Each wheel speed is linear tread speed.

```python
@dataclass(frozen=True, slots=True)
class DifferentialDrive:
    track_m: float = 0.4
    wheel_limit_mps: float = 1.2
    # Return left and right wheel speeds, scaled together to preserve curvature.
    def wheels(self, speed_mps: float, yaw_rate: float) -> tuple[float, float]: ...
    # Integrate a constant command over a positive interval in seconds.
    def advance(
        self,
        pose: Pose,
        speed_mps: float,
        yaw_rate: float,
        dt: float,
    ) -> Pose: ...
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/drive.py#L28)

### `Command`

```python
@dataclass(frozen=True, slots=True)
class Command:
    speed_mps: float
    yaw_rate: float
    target: Point
    cross_track_m: float
    complete: bool
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/drive.py#L62)

### `PurePursuit`

Track a simple open polyline in a fixed world frame.

```python
class PurePursuit:
    def __init__(
        self,
        path: Iterable[Point],
        *,
        lookahead_m: float=0.4,
        speed_mps: float=0.8,
        yaw_limit: float=2.0,
        tolerance_m: float=0.04,
    ) -> None: ...
    # Compute a new command using only a pose estimate and the supplied path.
    def step(self, pose: Pose) -> Command: ...
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/drive.py#L70)

## `control_lab.methods`

Seeded simulation of noisy scalar trajectory tracking at 30 Hz.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/methods.py#L55)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/methods.py#L63)

## `control_lab.tracking`

Velocity commands for a simulated scalar integrator, x_next = x + dt * u.

### `proportional`

Proportional feedback with symmetric saturation.

```python
def proportional(error: float, gain: float, limit: float) -> float: ...
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/tracking.py#L8)

### `PID`

Discrete error feedback with integral clamping and backward differences.

```python
@dataclass(slots=True)
class PID:
    kp: float
    ki: float
    kd: float
    limit: float
    def reset(self) -> None: ...
    def step(self, error: float, dt: float) -> float: ...
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/tracking.py#L27)

### `lqr`

Finite-horizon tracking of a fixed reference, clipping the first velocity.

```python
def lqr(
    error: float,
    dt: float,
    limit: float,
    *,
    horizon: int=30,
    q: float=1.0,
    r: float=0.1,
) -> float: ...
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/tracking.py#L64)

### `mpc`

First bounded velocity minimizing quadratic tracking and effort over future targets.

```python
def mpc(
    position: float,
    targets: Sequence[float],
    dt: float,
    limit: float,
    *,
    q: float=1.0,
    r: float=0.1,
) -> float: ...
```

[View source](https://github.com/johnhenning/control-lab/blob/d10c3093e957cd41856d7b8095d4c78d6084ed01/src/control_lab/tracking.py#L77)

# robotics-belief

Propagate uncertainty and correct state estimates.

[All packages](index.md) · [Source at `4cc97cf405`](https://github.com/johnhenning/robotics-belief/tree/4cc97cf40514a2cc4115e756a4f45caf313c430c/src)

## `robotics_belief.diagnostics`

Gaussian consistency checks and linear observability.

### `nees`

Normalized estimation error squared against a synchronized exact reference.

```python
def nees(
    estimate: Gaussian,
    truth: ArrayLike,
    *,
    stamp_ns: int,
    frame: str,
    yaw_index: int | None=None,
) -> float: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/diagnostics.py#L23)

### `nis`

Normalized innovation squared before an independent linear measurement update.

```python
def nis(
    prior: Gaussian,
    observation: Gaussian,
    matrix: ArrayLike | None=None,
    *,
    yaw_index: int | None=None,
) -> float: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/diagnostics.py#L38)

### `observability_rank`

Numerical rank of the discrete LTI observability matrix over n steps.

```python
def observability_rank(transition: ArrayLike, measurement: ArrayLike) -> int: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/diagnostics.py#L58)

## `robotics_belief.ekf`

First-order prediction and correction with independent additive Gaussian errors.

### `ekf_predict`

Propagate using (f(x), df/dx) and integrated process covariance in output coordinates.

```python
def ekf_predict(
    state: Gaussian,
    model: Model,
    process_cov: ArrayLike,
    stamp_ns: int,
    *,
    yaw_index: int | None=None,
) -> Gaussian: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/ekf.py#L21)

### `ekf_update`

Correct using (h(x), dh/dx). Angle indices refer to state and measurement separately.

```python
def ekf_update(
    prior: Gaussian,
    observation: Gaussian,
    model: Model,
    *,
    yaw_index: int | None=None,
    bearing_index: int | None=None,
) -> Gaussian: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/ekf.py#L37)

## `robotics_belief.gaussian`

Local Gaussian state updates in a caller-selected, fixed reference frame.

### `Gaussian`

An immutable Euclidean mean and full covariance in one frame, with time in ns.

```python
@dataclass(frozen=True, slots=True, init=False, eq=False)
class Gaussian:
    mean: Array
    cov: Array
    stamp_ns: int
    frame: str
    def __init__(
        self,
        mean: ArrayLike,
        cov: ArrayLike,
        stamp_ns: int,
        frame: str='world',
    ) -> None: ...
    # Add an independent fixed-frame increment with its integrated covariance.
    def predict(
        self,
        delta: ArrayLike,
        process_cov: ArrayLike,
        stamp_ns: int,
        *,
        yaw_index: int | None=None,
    ) -> 'Gaussian': ...
    # Full-state Kalman update with conditionally independent observation error.
    def update(
        self,
        observation: 'Gaussian',
        *,
        yaw_index: int | None=None,
    ) -> 'Gaussian': ...
    # Update from independent linear measurements z = Hx + noise in this frame.
    def condition(self, observation: 'Gaussian', matrix: ArrayLike) -> 'Gaussian': ...
    # Covariance intersection for unknown cross-correlation. Weight belongs to self.
    def intersect(
        self,
        other: 'Gaussian',
        weight: float,
        *,
        yaw_index: int | None=None,
    ) -> 'Gaussian': ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/gaussian.py#L14)

### `project_point`

Propagate ego (x,y,yaw) and independent body-frame point noise into ego.frame.

```python
def project_point(
    ego: Gaussian,
    xy: ArrayLike,
    sensor_cov: ArrayLike,
) -> Gaussian: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/gaussian.py#L98)

### `predict_velocity`

Propagate [x,y,vx,vy] with one independent constant acceleration draw per step.

```python
def predict_velocity(
    state: Gaussian,
    stamp_ns: int,
    acceleration_sigma_mps2: float,
) -> Gaussian: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/gaussian.py#L113)

## `robotics_belief.methods`

Compare raw observations, causal filtering and offline smoothing in planar motion.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/methods.py#L80)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/methods.py#L88)

## `robotics_belief.smoothing`

Offline fixed-interval smoothing with independent additive process noise.

### `rts_smooth`

Rauch–Tung–Striebel backward pass for linear states with independent process noise.

```python
def rts_smooth(
    filtered: Sequence[Gaussian],
    predicted: Sequence[Gaussian],
    transitions: Sequence[ArrayLike],
) -> tuple[Gaussian, ...]: ...
```

[View source](https://github.com/johnhenning/robotics-belief/blob/4cc97cf40514a2cc4115e756a4f45caf313c430c/src/robotics_belief/smoothing.py#L13)

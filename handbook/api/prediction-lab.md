# prediction-lab

Forecast motion and assess interactions.

[All packages](index.md) · [Source at `7390acf79f`](https://github.com/johnhenning/prediction-lab/tree/7390acf79f9bddeb4defed4917ac15c786b972b6/src)

## `prediction_lab.benchmark`

Controlled synthetic motion comparison with paired noisy measurements.

### `compare`

Run all baseline models on identical noisy histories.

```python
def compare(seed: int=41, trials: int=200) -> dict[str, object]: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/benchmark.py#L65)

## `prediction_lab.contracts`

Nanosecond timestamps and planar track samples shared by all models.

### `Forecast`

Isotropic Gaussian forecast of the latent center of one track.

```python
@dataclass(frozen=True, slots=True)
class Forecast:
    origin_ns: int
    target_ns: int
    position: Point
    sigma_m: float
    @property
    def horizon_s(self) -> float: ...
    @property
    def radius95_m(self) -> float: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/contracts.py#L12)

### `validate_sample`

```python
def validate_sample(t: int, point: Point) -> None: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/contracts.py#L36)

## `prediction_lab.history`

Causal motion baselines in a fixed planar frame.

### `forecast`

```python
def forecast(
    position: tuple[float, float],
    velocity: tuple[float, float],
    seconds: float,
) -> tuple[float, float]: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/history.py#L13)

### `predict`

Fit linear and regularized quadratic motion on one track.

```python
def predict(
    history: Iterable[Observation],
    horizons_s: Iterable[float]=(0.5, 1.0, 2.0),
    *,
    adaptive: bool=True,
    position_sigma_m: float=0.05,
    acceleration_sigma_mps2: float=1.5,
    maneuver_sigma_mps2: float=0.5,
) -> tuple[Forecast, ...]: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/history.py#L23)

## `prediction_lab.interaction`

Continuous closest approach for two planar discs under constant velocity.

### `Approach`

```python
@dataclass(frozen=True, slots=True)
class Approach:
    time_s: float
    distance_m: float
    clearance_m: float
    first_contact_s: float | None
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/interaction.py#L10)

### `closest_approach`

Compare synchronized states over [0, horizon_s], including tangency.

```python
def closest_approach(
    ego_xy: Point,
    ego_velocity: Point,
    other_xy: Point,
    other_velocity: Point,
    *,
    horizon_s: float=1.5,
    radius_m: float=0.47,
) -> Approach: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/interaction.py#L17)

## `prediction_lab.methods`

Paired trajectory forecast methods for the synthetic motion benchmark.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/methods.py#L37)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/methods.py#L49)

## `prediction_lab.metrics`

Offline evaluation against held-out position or contact labels.

### `Score`

```python
@dataclass(frozen=True, slots=True)
class Score:
    ade_m: float
    fde_m: float
    coverage95: float
    mean_nll: float
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/metrics.py#L11)

### `evaluate`

One forecast window with exactly matching, ordered ground-truth targets.

```python
def evaluate(
    predictions: Sequence[Forecast],
    truth: Sequence[Observation],
) -> Score: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/metrics.py#L18)

### `brier_score`

Mean squared probability error against aligned binary contact labels.

```python
def brier_score(
    probabilities: Sequence[float],
    outcomes: Sequence[bool],
) -> float: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/metrics.py#L39)

## `prediction_lab.risk`

Per-horizon planar collision probabilities, independent of observed outcomes.

### `collision_probability`

Probability of overlap for a Gaussian relative center with isotropic per-axis sigma.

```python
def collision_probability(
    distance_m: float,
    sigma_m: float,
    radius_m: float,
) -> float: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/risk.py#L16)

### `trajectory_risk`

Mix aligned future trajectories of one object, assuming independent ego noise.

```python
def trajectory_risk(
    modes: Sequence[tuple[float, Sequence[Forecast]]],
    ego: Sequence[Observation],
    radius_m: float,
    *,
    ego_sigma_m: float=0.0,
) -> tuple[float, ...]: ...
```

[View source](https://github.com/johnhenning/prediction-lab/blob/7390acf79f9bddeb4defed4917ac15c786b972b6/src/prediction_lab/risk.py#L53)

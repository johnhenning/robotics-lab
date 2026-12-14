# robotics-sim

Generate sensor observations and step simulated robots.

[All packages](index.md) · [Source at `d2655fbd29`](https://github.com/johnhenning/robotics-sim/tree/d2655fbd2968349a317b4dde8b749280c15fc7bb/src)

## `robotics_sim.crossing`

Closed-loop MuJoCo fixture. The planar cart has fixed heading and two velocity servos.

### `Observation`

No world poses, simulator geometry IDs or scenario flags.

```python
@dataclass(frozen=True)
class Observation:
    tick: int
    delta: np.ndarray
    local_xy: np.ndarray
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/crossing.py#L23)

### `Reference`

```python
@dataclass(frozen=True)
class Reference:
    cart: tuple[float, float]
    box: tuple[float, float] | None
    actor: tuple[float, float] | None
    clearance: float
    contact: bool
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/crossing.py#L32)

### `Crossing`

Fixed 30 Hz sensor/control ticks over 300 Hz physics. Actions in m/s.

```python
class Crossing:
    def __init__(
        self,
        *,
        changed: bool,
        crossing: bool,
        seed: int,
        range_noise: float=0.006,
        odom_noise: float=0.0015,
        dropout: float=0.0,
    ) -> None: ...
    # Move or remove the crate between ticks without resetting physics or sensors.
    def set_box(self, box: tuple[float, float] | None) -> None: ...
    # Resume the crossing at its current simulation-time phase or remove it.
    def set_actor(self, enabled: bool) -> None: ...
    def reference(self) -> Reference: ...
    def sense(self) -> Observation: ...
    def advance(self, vx: float, vy: float) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/crossing.py#L48)

## `robotics_sim.fetch`

Optional, headless Gymnasium-Robotics Fetch manipulation environment.

### `Observation`

Idealized Gym kinematics in metres. No reward, success or achieved goal.

```python
@dataclass(frozen=True, slots=True)
class Observation:
    tick: int
    seconds: float
    gripper: Point
    relative_block: Point
    fingers: tuple[float, float]
    goal: Point
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/fetch.py#L14)

### `Reference`

Post-action evaluation. Reset has no associated reward or success flag.

```python
@dataclass(frozen=True, slots=True)
class Reference:
    tick: int
    block: Point
    distance_m: float
    reward: float | None
    success: bool | None
    terminated: bool
    truncated: bool
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/fetch.py#L26)

### `FetchPickAndPlace`

Run the stock sparse-reward task. Reset before stepping and close after use.

```python
class FetchPickAndPlace:
    def __init__(self) -> None: ...
    def reset(self, seed: int) -> Observation: ...
    def step(self, action: ArrayLike) -> Observation: ...
    def reference(self) -> Reference: ...
    def close(self) -> None: ...
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/fetch.py#L43)

### `scripted_action`

Experimental 25 Hz feedback baseline. Approach, grasp, lift, then carry and hold.

```python
def scripted_action(obs: Observation) -> np.ndarray: ...
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/fetch.py#L115)

## `robotics_sim.geometry`

World-space geometry for MuJoCo body recordings.

### `capsule_geometry`

Refresh derived state and snapshot capsule endpoints and radii in metres.

```python
def capsule_geometry(
    model: _Model,
    data: _Data,
) -> tuple[np.ndarray, np.ndarray]: ...
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/geometry.py#L19)

## `robotics_sim.methods`

Deterministic policy comparisons in the headless MuJoCo corridor.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/methods.py#L71)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/methods.py#L79)

## `robotics_sim.scenes`

Headless physics adapters. All positions are metres in Z-up world coordinates.

### `Frame`

```python
@dataclass(frozen=True)
class Frame:
    seconds: float
    segments: np.ndarray
    radii: np.ndarray
    contacts: int
    done: bool
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/scenes.py#L13)

### `humanoid`

Run Humanoid-v5. Close the generator on early exit.

```python
def humanoid(
    policy: Callable[[np.ndarray], np.ndarray],
    *,
    seed: int=0,
    steps: int=250,
) -> Iterator[Frame]: ...
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/scenes.py#L21)

### `corridor`

Scripted range sensor. Return time, origin and world hits for two scene variants.

```python
def corridor(
    *,
    changed: bool=False,
    count: int=60,
) -> Iterator[tuple[float, np.ndarray, np.ndarray]]: ...
```

[View source](https://github.com/johnhenning/robotics-sim/blob/d2655fbd2968349a317b4dde8b749280c15fc7bb/src/robotics_sim/scenes.py#L47)

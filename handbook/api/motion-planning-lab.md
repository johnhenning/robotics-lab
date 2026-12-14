# motion-planning-lab

Check clearance and search occupancy grids.

[All packages](index.md) · [Source at `c92bb167f8`](https://github.com/johnhenning/motion-planning-lab/tree/c92bb167f8215d0a802d255d68bdc135a8aca7ca/src)

## `motion_planning_lab.clearance`

One-dimensional route checks on filtered sensor returns.

### `blocked`

```python
def blocked(
    clearance: float | None,
    distance: float,
    margin: float,
) -> bool | None: ...
```

[View source](https://github.com/johnhenning/motion-planning-lab/blob/c92bb167f8215d0a802d255d68bdc135a8aca7ca/src/motion_planning_lab/clearance.py#L6)

## `motion_planning_lab.grid`

Planar A* on an inflated snapshot of occupied square cells.

### `astar`

Return exact endpoints and intermediate centres, or [] if no route exists.

```python
def astar(
    start: Point,
    goal: Point,
    occupied: Iterable[tuple[float, float, float]],
    *,
    radius: float=0.24,
    margin: float=0.08,
    bounds: tuple[float, float, float, float]=(0.0, -2.5, 10.0, 2.5),
    resolution: float=0.2,
) -> list[Point]: ...
```

[View source](https://github.com/johnhenning/motion-planning-lab/blob/c92bb167f8215d0a802d255d68bdc135a8aca7ca/src/motion_planning_lab/grid.py#L12)

### `conservative_astar`

Reserve possible hidden volume behind each return, then plan on the expanded grid.

```python
def conservative_astar(
    start: Point,
    goal: Point,
    occupied: Iterable[tuple[float, float, float]],
    *,
    radius: float=0.24,
    margin: float=0.08,
    bounds: tuple[float, float, float, float]=(0.0, -2.5, 10.0, 2.5),
    resolution: float=0.2,
    occlusion_depth: float=1.0,
) -> list[Point]: ...
```

[View source](https://github.com/johnhenning/motion-planning-lab/blob/c92bb167f8215d0a802d255d68bdc135a8aca7ca/src/motion_planning_lab/grid.py#L84)

## `motion_planning_lab.methods`

Compare geometric planners on one seeded, pre-inflated occupancy grid.

### `methods`

```python
def methods() -> list[Method]: ...
```

[View source](https://github.com/johnhenning/motion-planning-lab/blob/c92bb167f8215d0a802d255d68bdc135a8aca7ca/src/motion_planning_lab/methods.py#L54)

### `main`

```python
def main() -> None: ...
```

[View source](https://github.com/johnhenning/motion-planning-lab/blob/c92bb167f8215d0a802d255d68bdc135a8aca7ca/src/motion_planning_lab/methods.py#L62)

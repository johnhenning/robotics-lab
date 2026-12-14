# motion-planning-lab

Check clearance and search occupancy grids.

[All packages](index.md) · [Source at `c66daf2414`](https://github.com/johnhenning/motion-planning-lab/tree/c66daf2414a401c485e5a652bb5ec5b0bcb745d3/src)

## `motion_planning_lab`

Planar routing and one-dimensional route feasibility.

### `blocked`

```python
def blocked(
    clearance: float | None,
    distance: float,
    margin: float,
) -> bool | None: ...
```

[View source](https://github.com/johnhenning/motion-planning-lab/blob/c66daf2414a401c485e5a652bb5ec5b0bcb745d3/src/motion_planning_lab/__init__.py#L10)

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

[View source](https://github.com/johnhenning/motion-planning-lab/blob/c66daf2414a401c485e5a652bb5ec5b0bcb745d3/src/motion_planning_lab/grid.py#L50)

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

[View source](https://github.com/johnhenning/motion-planning-lab/blob/c66daf2414a401c485e5a652bb5ec5b0bcb745d3/src/motion_planning_lab/grid.py#L122)

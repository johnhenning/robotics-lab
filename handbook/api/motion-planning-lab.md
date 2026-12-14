# motion-planning-lab

Check clearance and search occupancy grids.

[All packages](index.md) · [Source at `80bbbb1f36`](https://github.com/johnhenning/motion-planning-lab/tree/80bbbb1f36544bc85fc54e79bba86d4cb1dcce61/src)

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

[View source](https://github.com/johnhenning/motion-planning-lab/blob/80bbbb1f36544bc85fc54e79bba86d4cb1dcce61/src/motion_planning_lab/clearance.py#L6)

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

[View source](https://github.com/johnhenning/motion-planning-lab/blob/80bbbb1f36544bc85fc54e79bba86d4cb1dcce61/src/motion_planning_lab/grid.py#L12)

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

[View source](https://github.com/johnhenning/motion-planning-lab/blob/80bbbb1f36544bc85fc54e79bba86d4cb1dcce61/src/motion_planning_lab/grid.py#L84)

# Python API reference

Choose the package that owns the operation. Each page groups declarations by defining module and links to the exact source revision.

- [robotics-lab](robotics-lab.md) — Compose navigation scenarios and assess experiments
- [robotics-core](robotics-core.md) — Timestamp observations and transport messages
- [robotics-runtime](robotics-runtime.md) — Schedule callbacks and measure execution
- [robotics-sim](robotics-sim.md) — Generate sensor observations and step simulated robots
- [robotics-viz](robotics-viz.md) — Record geometry and serve interactive simulations
- [slam-lab](slam-lab.md) — Estimate motion and evaluate trajectories
- [robotics-belief](robotics-belief.md) — Propagate uncertainty and correct state estimates
- [perception-lab](perception-lab.md) — Project depth, track objects and map occupancy
- [prediction-lab](prediction-lab.md) — Forecast motion and assess interactions
- [reasoning-lab](reasoning-lab.md) — Select task actions and recovery behavior
- [motion-planning-lab](motion-planning-lab.md) — Check clearance and search occupancy grids
- [control-lab](control-lab.md) — Track targets and simulate differential drive
- [robotics-bench](robotics-bench.md) — Manage datasets and compare deadline measurements

## Reading the signatures

Class blocks include public annotated fields, defaults, constructors and methods. A trailing ellipsis stands for the implementation. The generator omits inherited members, generated constructors, re-exports and private modules. SLAM coverage focuses on sensor data, estimation and evaluation. Optional dependencies may be required at runtime.

## Refresh the reference

Use Python 3.12 from the workspace containing all 13 sibling checkouts. Update their local `origin/main` references first. The generator reads Git objects without importing packages or including uncommitted edits. Source links point to the latest commit affecting each repository's `src` tree.

```sh
uv run --no-project --python 3.12 python robotics-lab/scripts/generate_reference.py --workspace .
uv run --no-project --python 3.12 python robotics-lab/scripts/generate_reference.py --workspace . --check
```

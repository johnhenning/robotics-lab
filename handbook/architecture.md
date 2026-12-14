# Architecture and source

RoboLab is a group of sibling Git repositories. The integration point is [robotics-lab](https://github.com/johnhenning/robotics-lab). Start in `examples/navigation.py` for a full episode or `src/robotics_lab/navigation.py` for decisions without a simulator. The web process is optional.

## Find the owner of a change

| Repository | Open this first | Change here |
|---|---|---|
| [robotics-lab](https://github.com/johnhenning/robotics-lab) | `examples/navigation.py`, `examples/worker.py`, `src/robotics_lab/timing.py` | Episode wiring, inputs, evaluation and remote worker protocol |
| [robotics-core](https://github.com/johnhenning/robotics-core) | `src/robotics_core/timing.py`, `transport.py`, `native/src/channel.rs` | Clock, freshness and Rust transport |
| [robotics-runtime](https://github.com/johnhenning/robotics-runtime) | `include/`, `src/robotics_runtime/scheduler.py`, `batch.py` | C++ dispatch and experiment queues |
| [robotics-sim](https://github.com/johnhenning/robotics-sim) | `src/robotics_sim/scenes.py`, `crossing.py`, `geometry.py` | Physics, sensors, disturbances |
| [slam-lab](https://github.com/johnhenning/slam-lab) | [Package map](estimation.md#find-a-slam-implementation), `src/slam_lab/rgbd.py` | Recorded camera tracking and SLAM research |
| [robotics-belief](https://github.com/johnhenning/robotics-belief) | `src/robotics_belief/ekf.py`, `smoothing.py` | Probabilistic state updates |
| [perception-lab](https://github.com/johnhenning/perception-lab) | `src/perception_lab/segmentation.py`, `tracking.py` | Scan tracks, grid updates, depth projection |
| [prediction-lab](https://github.com/johnhenning/prediction-lab) | `src/prediction_lab/history.py`, `risk.py`, `metrics.py` | Forecasts, closest approach and risk |
| [reasoning-lab](https://github.com/johnhenning/reasoning-lab) | `src/reasoning_lab/behavior.py`, `agent.py`, `apple.py` | Task recovery, decision tools and optional offline inference |
| `robotics-safety` (private) | `src/robotics_safety/planar.py`, `constraints.py` | Limit simulated planar motion using local scans and command age |
| [motion-planning-lab](https://github.com/johnhenning/motion-planning-lab) | `src/motion_planning_lab/grid.py`, `clearance.py` | Grid search and route feasibility |
| [control-lab](https://github.com/johnhenning/control-lab) | `src/control_lab/drive.py`, `tracking.py` | Feedback laws and differential drive |
| [robotics-bench](https://github.com/johnhenning/robotics-bench) | `src/robotics_bench/datasets.py`, `timing.py` | Dataset validation, scoring and export |
| [robotics-viz](https://github.com/johnhenning/robotics-viz) | `src/robotics_viz/studio.py`, `recording.py`, `web/` | Session, recordings, HTTP and browser views |

## From a scan to a command

1. `Episode.step` advances the previous command through the delay queue, then calls `Crossing.sense`. Tick zero has no prior motion.
2. `Navigator.observe` stamps a scan, sends little-endian float32 XY coordinates through a bounded channel and verifies the sequence. The sample carries simulation nanoseconds. Host latency is measured separately.
3. Estimated displacement propagates the pose. A correction uses observed walls near the rectangular map prior. This fixed-heading cart maps local metres to world metres by translation. For arbitrary yaw, rotate first. The [RGB-D odometry exercise](estimation.md) operates in its own camera frames.
4. The tracker and forecaster provide estimated objects to a local planner. The optional [decision agent](planner.md#run-a-supervised-agent) can hold or accept a detour. A controller converts a waypoint to a bounded velocity request. After delay and overrides, the supervisor checks the latest local scan before the simulator advances.
5. Only after observation and action does the episode query `reference()` for scoring. Keep `cart`, `actor`, `box`, true clearance, contact and pose error out of extensions. During replay, explicitly select observation fields. The logged scan is downsampled and transformed, so it cannot reconstruct every raw return.

## Perception and prediction

Replace the tracker at `Navigator` construction. Preserve the `update` inputs, stable track IDs and time-ordered world positions. Histories hold at most 18 samples and reset after gaps above 40 ms. The current forecaster starts after eight observations and projects 0.25, 0.5 and 1 second ahead. Add a test where an object disappears and returns before evaluating average accuracy.

A new predictor should run first on those same histories. Score each horizon only when a matching future observation exists. Report coverage and missing forecasts alongside error. The risk overlay is diagnostic. Interactive yielding uses a separate closest-approach check on estimated velocities.

## Reasoning, planning and control

`Planner.plan` returns a decision, waypoint and optional hazard. The interactive rule can alter a yield. Uncertain localization can request a stop and a near return can trigger braking. The task tree and grid candidate are logged after control. Changing the diagnostic grid alone will not change the trajectory.

To add a feedback law, implement it in `control-lab` and test saturation and reset behavior there. Select it in `Navigator.velocity` and the headless argument validation. Reset state on hold and relocalization. Compare against the existing controller on matched [experiments](experiments.md) before adding a Studio setting. A remote worker must advertise or demonstrate support before use.

## From code to a release

[Python reference](api/index.md) links symbols to their source revisions. The Mac mini runs a packaged Studio release with separate private data and recordings. Editing a checkout changes local runs only. A docs publish updates static files independently. See [contributing and publishing](contribute.md).

## Update a caller after a move

If a function moves, keep its existing package import available for users. Inside the package, import from the defining module so a dependency never has to import a partially initialized package. For example, `robotics_runtime.telemetry` imports `Event` from `scheduler`, and callers can still import `Event` from `robotics_runtime`. Test that these names refer to the same object.

When a data type crosses a package boundary, check a consumer against an installed wheel. The following example builds prediction-lab and runs its forecast guide outside the development environment. Start in the workspace directory. Use an empty output directory so the wildcard selects one wheel.

```sh

uv build --wheel prediction-lab --out-dir prediction-lab/reports/guide-wheel
uv run --no-project --python 3.14 --isolated --with prediction-lab/reports/guide-wheel/*.whl prediction-lab/examples/guide/forecast.py
```

If you change a native interface, rebuild the [transport or scheduler](runtime.md) before running the integration checks. Refresh the [API pages](api/index.md) after the owning change reaches main.

# Architecture and source

RoboLab is a group of sibling Git repositories. The integration point is [robotics-lab](https://github.com/johnhenning/robotics-lab). Start in `examples/navigation.py` for a full episode or `src/robotics_lab/navigation.py` for decisions without a simulator. The web process is optional.

## Find the owner of a change

| Repository | Open this first | Change here |
|---|---|---|
| [robotics-lab](https://github.com/johnhenning/robotics-lab) | `examples/navigation.py`, `examples/worker.py` | Episode wiring, inputs, evaluation and remote worker protocol |
| [robotics-core](https://github.com/johnhenning/robotics-core) | `src/robotics_core/transport.py`, `native/` | Clock, freshness and Rust transport |
| [robotics-runtime](https://github.com/johnhenning/robotics-runtime) | `include/`, `src/robotics_runtime/batch.py` | C++ dispatch and experiment queues |
| [robotics-sim](https://github.com/johnhenning/robotics-sim) | `src/robotics_sim/crossing.py` | Physics, sensors, disturbances |
| [slam-lab](https://github.com/johnhenning/slam-lab) | `src/slam_lab/rgbd.py` | Recorded camera tracking and SLAM research |
| [robotics-belief](https://github.com/johnhenning/robotics-belief) | `src/robotics_belief/ekf.py` | Probabilistic state updates |
| [perception-lab](https://github.com/johnhenning/perception-lab) | `src/perception_lab/tracking.py` | Scan tracks, grid updates, depth projection |
| [prediction-lab](https://github.com/johnhenning/prediction-lab) | `src/prediction_lab/interaction.py` | Forecasts, closest approach and risk |
| [reasoning-lab](https://github.com/johnhenning/reasoning-lab) | `src/reasoning_lab/behavior.py` | Task transitions and recovery |
| [motion-planning-lab](https://github.com/johnhenning/motion-planning-lab) | `src/motion_planning_lab/grid.py` | Grid search and route feasibility |
| [control-lab](https://github.com/johnhenning/control-lab) | `src/control_lab/drive.py` | Feedback laws and differential drive |
| [robotics-bench](https://github.com/johnhenning/robotics-bench) | `src/robotics_bench/datasets.py` | Dataset validation, scoring and export |
| [robotics-viz](https://github.com/johnhenning/robotics-viz) | `src/robotics_viz/studio.py`, `web/` beside it | Session, recordings, HTTP and browser views |

## From a scan to a command

1. `Episode.step` advances the previous command through the delay queue, then calls `Crossing.sense`. Tick zero has no prior motion.
2. `Navigator.observe` stamps a scan, sends little-endian float32 XY coordinates through a bounded channel and verifies the sequence. The sample carries simulation nanoseconds. Host latency is measured separately.
3. Estimated displacement propagates the pose. A correction uses observed walls near the rectangular map prior. This fixed-heading cart maps local metres to world metres by translation. For arbitrary yaw, rotate first. The [RGB-D odometry exercise](estimation.md) operates in its own camera frames.
4. The tracker and forecaster provide estimated objects to a local planner. A controller converts a waypoint to a bounded velocity. That command applies to a later interval.
5. Only after observation and action does the episode query `reference()` for scoring. Keep `cart`, `actor`, `box`, true clearance, contact and pose error out of extensions. During replay, explicitly select observation fields. The logged scan is downsampled and transformed, so it cannot reconstruct every raw return.

## Perception and prediction

Replace the tracker at `Navigator` construction. Preserve the `update` inputs, stable track IDs and time-ordered world positions. Histories hold at most 18 samples and reset after gaps above 40 ms. The current forecaster starts after eight observations and projects 0.25, 0.5 and 1 second ahead. Add a test where an object disappears and returns before evaluating average accuracy.

A new predictor should run first on those same histories. Score each horizon only when a matching future observation exists. Report coverage and missing forecasts alongside error. The risk overlay is diagnostic. Interactive yielding uses a separate closest-approach check on estimated velocities.

## Reasoning, planning and control

`Planner.plan` returns a decision, waypoint and optional hazard. The interactive rule can alter a yield. Uncertain localization can request a stop and a near return can trigger braking. The task tree and grid candidate are logged after control. Changing the diagnostic grid alone will not change the trajectory.

To add a feedback law, implement it in `control-lab` and test saturation and reset behavior there. Select it in `Navigator.velocity` and the headless argument validation. Reset state on hold and relocalization. Compare against the existing controller on matched [experiments](experiments.md) before adding a Studio setting. A remote worker must advertise or demonstrate support before use.

## From code to a release

[Python reference](api/index.md) links symbols to their source revisions. The Mac mini runs a packaged Studio release with separate private data and recordings. Editing a checkout changes local runs only. A docs publish updates static files independently. See [contributing and publishing](contribute.md).

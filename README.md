# robotics-lab

Scenario orchestration and end-to-end robotics integration.

## Initial scope

Validate deterministic sensor timestamps and run a changed-corridor check using adjacent repositories. Integration uses scripted sensor poses. SLAM evaluation remains separate.

## Development

```sh
uv sync --locked
uv run --no-sync ruff check .
uv run --no-sync ruff format --check .
uv run --no-sync pyrefly check
uv run --no-sync pytest -q
uv build --wheel
```

Import `robotics_lab` from Python 3.12. See [the executable examples](tests/test_baseline.py).
The [integration project](https://github.com/johnhenning/robotics-lab) coordinates
the stack. Keep the package usable without sibling checkouts. Research use only.

## Run the integration fixture

Check out the other nine new packages beside this project and run
`sh run-corridor.sh`. Start with a fresh reports/corridor.rrd path.
The script installs sibling packages into a temporary uv overlay. It checks
60 scripted observations per layout and records the scans in Rerun. The
obstacle moves into the route on the second pass. Prediction, controller
and deadline fixtures run separately. They do not measure performance.
The simulator supplies known poses. The next step is to substitute an
estimator and assess tracking independently of the route decision.

## Projects

- [robotics-core](https://github.com/johnhenning/robotics-core) — Shared timing, coordinate frames and data contracts for robotics
- [robotics-sim](https://github.com/johnhenning/robotics-sim) — Headless simulation, synthetic sensors and robot environments
- [robotics-viz](https://github.com/johnhenning/robotics-viz) — Rerun recordings and robot telemetry visualization
- [robotics-bench](https://github.com/johnhenning/robotics-bench) — Reproducible robotics experiments and performance metrics
- [perception-lab](https://github.com/johnhenning/perception-lab) — Scene perception, geometry and object tracking
- [prediction-lab](https://github.com/johnhenning/prediction-lab) — Motion forecasting and uncertainty for dynamic scenes
- [reasoning-lab](https://github.com/johnhenning/reasoning-lab) — Task decisions and recovery under uncertainty
- [motion-planning-lab](https://github.com/johnhenning/motion-planning-lab) — Geometric planning and trajectory feasibility
- [control-lab](https://github.com/johnhenning/control-lab) — Feedback control and simulation-based controller evaluation
- [slam-lab](https://github.com/johnhenning/slam-lab) — State estimation and [system design](https://github.com/johnhenning/slam-lab/blob/main/docs/ROBOTICS_ARCHITECTURE.md)

## Scheduled corridor

Run `sh run-scheduled.sh edf` or `sh run-scheduled.sh fixed` with the
[robotics-runtime](https://github.com/johnhenning/robotics-runtime) and
other sibling checkouts on main. Requires C++20. The original fixture
remains available without this extension.

Each layout runs a 30 Hz MuJoCo range task and 100 Hz decision task on
one cooperative lane. A control tick can precede the initial scan. Missing
or stale simulation data yields observe. The example computes illustrative
speed requests. It never applies them to the scripted sensor. Logical
simulation time drives freshness while actual steady time drives misses.
Each periodic job has a deadline, including the last. Logs and recordings
are written after dispatch to fresh reports directories. This checks
integration under load and gives no control safety guarantee.

A disposable scan warms the simulator before each layout. Its wall time
is printed separately. Each measured callback still performs ray queries.
The new scene is constructed in the first measured scan. A late callback
cannot be preempted. Deadline misses include its effect on later jobs.

## Pose, surface and entity uncertainty

Check out [robotics-belief](https://github.com/johnhenning/robotics-belief)
and the other sibling repositories. Run `sh run-beliefs.sh` with Rust and
Python 3.12 installed or pass a compatible local robotics-transport wheel
as the first argument. The script prints a fresh output directory. Open
the resulting original.rrd and changed.rrd in Rerun and scrub the elapsed
timeline between frames 44 and 45. The matching JSON files contain the
raw scan in world coordinates, means and marginal covariances, estimates,
forecast horizons, sensor channel statistics and scores. Each planar state
is encoded as [x, y, var(x), cov(x,y), var(y)] in metres and metres squared.

The `Scene` constructor in [the replay](examples/beliefs.py) accepts a scan
stream, tracker, channel, forecaster and point projection. Supply fresh
state per layout. The bundled fixture adds an analytical moving disc to
MuJoCo rays by taking the nearest hit. It simulates noisy world odometry
and independent pose fixes at frames 10, 45 and 55. Seed 41, one motion
path shared between layouts. Simulation time drives availability. The
in-process Rust FIFO is consumed immediately. This checks delivery, with
no end-to-end scheduling claim.

- Blue shows the filtered robot position and a separate yaw interval.
- Green shows the current scan. Every twelfth return gets a contour from
  propagated pose covariance and 6 mm per-axis sensor noise.
- Orange shows visible cluster centers with propagated pose uncertainty
  and assumed 5 cm per-axis local uncertainty. Wall fragments can appear.
- Purple shows conditional 0.5 s forecasts. JSON includes 0.25 and 1 s too.
  The motion model omits shared localization error and associations.
  A pose fix can disturb the recent history used to estimate velocity.

All intervals are nominal marginal 95% regions. They exclude object extent.
Returns share pose uncertainty. This fixture does not estimate a joint map
posterior, calibrated perception uncertainty or the covariance of visual SLAM.
The evaluator selects the nearest first-frame track to the simulated disc,
follows that ID without rematching and scores the predicted visible center
against the physical disc center. It reports valid forecasts over eligible
origins, including the initial history-building gap in the denominator.

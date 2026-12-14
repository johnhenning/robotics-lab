# Evaluate localization and SLAM

Start in the workspace directory containing the sibling repositories. Use Python 3.14 and uv. The first exercise uses simulated sensors and a known landmark map. The second estimates motion from recorded RGB-D images. Each command writes a new run, so choose a fresh output directory for a repeat.

## Compare wheel odometry and landmark corrections

Run the straight path and quarter circle with the same initial uncertainty, seed and pure pursuit controller. The command adds the control and belief checkouts to a temporary environment.

```sh
uv run --project robotics-lab --locked --isolated \
  --with ./control-lab --with ./robotics-belief \
  --refresh-package control-lab --refresh-package robotics-belief \
  python robotics-lab/examples/drive_ekf.py --check --confidence --seeds 41 \
  --output robotics-lab/reports/tutorial-41
```

Each path produces three JSON logs. Wheel odometry propagates pose from noisy wheel increments at 30 Hz. The extended Kalman filter (EKF) additionally corrects its estimate every fifth tick with ranges and bearings to two known landmarks. Both use a world-frame state of X and Y in metres and counterclockwise yaw in radians. The third run adds a confidence requirement for stopping.

The controller normally reports completion within 4 cm of the estimated goal. Confidence stopping adds the radius of a disk enclosing the nominal 95% XY ellipse to the estimated distance before comparing with 4 cm. On the straight path, seed 41 illustrates why this matters.

| Method | Completion tick | XY estimation RMSE | True terminal gap |
| --- | ---: | ---: | ---: |
| Wheel odometry | 207 | 126.9 mm | 250.3 mm |
| EKF | 209 | 12.0 mm | 42.9 mm |
| EKF with confidence stopping | 216 | 11.8 mm | 28.1 mm |

These are single-seed simulation results. All three controllers declared completion. Only the last finished within 4 cm of the actual goal in this example. Compare multiple seeds before choosing a stopping rule.

## Replay without leaking the answer

In `examples/drive_ekf.py`, the simulator advances with `applied`, generates noisy observations, then calls `odometry` and `correct`. The controller receives the resulting belief and produces `next_command`. The evaluator uses `reference` afterward.

`--check` verifies motion and observation Jacobians by finite differences. It also reconstructs the filter from the initial prior, known landmarks, wheel increments, readings and timestamps. It checks the replayed means, covariances and commands against saved outputs. To test a new sensor, add its expected measurement and Jacobian beside `observe`. Keep simulated measurement generation separate. Supply measurement covariance in the matching units and wrap angular residuals across ±π.

Inspect normalized estimation error squared (`nees`) alongside position error. A small error can still be inconsistent with an extremely narrow covariance. Compare independent trials and preserve failures when testing calibration.

## Replay recorded RGB-D odometry

Use a locally provisioned TUM Freiburg 1 sequence with `rgb.txt`, `depth.txt`, `groundtruth.txt` and the referenced PNG files. Check the dataset terms before acquiring it. This command uses local data and CPU feature tracking. It needs no pretrained weights. Run from a terminal that permits the profiler to read its own process memory.

```sh
uv run --project slam-lab --locked --extra benchmark --isolated \
  python slam-lab/scripts/benchmark_rgbd.py \
  --data slam-lab/data/tum/rgbd_dataset_freiburg1_xyz \
  --output slam-lab/reports/handbook-rgbd-01
```

The script associates RGB and depth timestamps within 20 ms and converts depth values to metres by dividing by 5,000. It assumes Freiburg 1 intrinsics. The tracker receives calibrated packets. A separate callback reads the reference trajectory after the method closes.

```sh
uv run --no-project --python 3.14 \
  python robotics-lab/examples/handbook/inspect_rgbd.py slam-lab/reports/handbook-rgbd-01
```

[Edit inspect_rgbd.py](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/inspect_rgbd.py). Pass a different benchmark output directory to inspect another run. To compare short-term drift, print `rpe_translation_rmse_m` from `score` alongside the aligned trajectory error.

A local rehearsal paired 792 of 798 colour images. The tracker emitted 792 poses and 790 matched reference timestamps. Absolute trajectory error after rigid SE(3) alignment was 36.4 mm RMS. The reference stream has a different sampling rate. Use `estimate_fraction` to measure tracking coverage and `sampled_gt_match_fraction` to measure scoring coverage. Push latency measures the adapter call. Replay throughput also includes decoding, validation, hashing and final drain. This exercise measures odometry without loop closure.

## Add an estimator to the SLAM runner

1. Use `slam_lab.sensor_experiment.run_sensors` for calibrated packets. Declare the sensor kinds, clock offsets, sensor-to-body transforms and anchor sensor. For monocular RGB, use `slam_lab.experiments.run_experiment`.
2. Pass a factory that constructs a fresh method for each run. Implement `push`, `finish` and idempotent `close`. Drain work in `finish`. Return rigid camera-to-world poses at original sampled timestamps in seconds. Omit lost estimates and report coverage.
3. Keep causal outputs separate from final graph-corrected poses. Compare `trajectory_online.tum` when available with `trajectory.tum`. Record the input hash, source revision, calibration and alignment with the results.
4. For localization against a frozen map, establish the map frame from the mapping session alone. Use `slam_lab.map_reuse.score_query` with one reference per query timestamp. Declare translation, rotation and consecutive-fix thresholds before testing. Fitting the query trajectory to its own reference would conceal absolute errors.

Run the offline contract tests before trying a new sensor stream.

```sh
uv run --project slam-lab --locked --extra benchmark --isolated \
  pytest -q slam-lab/tests/test_sensors.py slam-lab/tests/test_map_reuse.py
```

## Measure pose availability under depth loss

Use a revision of `slam-lab` that includes [the depth outage benchmark](https://github.com/johnhenning/slam-lab/pull/78). Repeat the XYZ run with a fresh output path and the following flags.

```sh
uv run --project slam-lab --locked --extra benchmark --isolated \
  python slam-lab/scripts/benchmark_rgbd.py \
  --data slam-lab/data/tum/rgbd_dataset_freiburg1_xyz \
  --output slam-lab/reports/xyz-outage --drop-depth 3 --period 30
```

The replay blanks depth in the first three associated pairs of every 30. It preserves the RGB images and original timestamps. In `coverage.json`, compare `paired_to_pose` with `rgb_to_pose` and `rgb_to_scored` to separate association losses from tracking and scoring gaps.

| Sequence | Available poses after masking | Longest interval between poses | ATE on common scored timestamps, baseline → masked |
|---|---:|---:|---:|
| fr1 xyz | 711 / 792 pairs | 136.6 ms | 36.16 → 31.39 mm |
| fr1 desk | 513 / 573 pairs | 200.0 ms | 55.90 → 59.98 mm |

These local measurements use independent rigid alignment after intersecting timestamp pairs, with 709 shared matches on xyz and 513 on desk. The lower xyz error describes surviving poses only. Missing coverage can still interrupt downstream control. Check leading and trailing losses separately because the interval statistic excludes both ends.

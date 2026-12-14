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
  pytest -q slam-lab/tests/test_sensors.py slam-lab/tests/mapping/test_map_reuse.py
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

## Find a SLAM implementation

Start with the [SLAM package map](https://github.com/johnhenning/slam-lab/blob/main/docs/ARCHITECTURE.md#package-map). The public experiment, pipeline, sensor and model adapter interfaces remain at the top level of `slam_lab`. For a change to the implementation, start in one of these packages and run the related tests.

| Package | Example change |
| --- | --- |
| `tracking` | Change the local tracker or learned mapping schedule |
| `mapping` | Change submap persistence, loop retrieval or pose graph optimization |
| `learning` | Train a model, change preprocessing or export a checkpoint |
| `bridges` | Integrate an external solver in its own process |
| `solvers.da3` | Launch DA3 with the optional `da3` group and check CPU inference |
| `streams` | Add a dataset reader or change observation transport |
| `diagnostics` | Measure resource use or export experiment metrics |

For example, an extension importing `slam_lab.graph` must now import `slam_lab.mapping.graph`. The package map lists all moved modules. Existing VGGT factory strings still load.

## Verify DA3 locally

Run the [two-view smoke test](https://github.com/johnhenning/slam-lab/blob/main/src/slam_lab/solvers/da3/smoke.py) from the workspace. The `da3` group adds the optional dependencies to SLAM Lab’s existing `.venv` using its root `uv.lock`. The test uses synthetic images and randomly initialized weights. Expect depth with shape `(2, 126, 168)`. This checks the CPU inference path only.

```sh
cd slam-lab
uv run --group da3 slam-da3 -m slam_lab.solvers.da3.smoke
```

SLAM Lab pins NumPy 2.5.5 on Python 3.14. This experimental configuration exceeds DA3’s declared Python and NumPy versions. It uses SLAM Lab’s headless OpenCV package. On macOS the launcher shares one OpenMP library between Torch and PyCOLMAP and uses the Torch fallback for xFormers. The Linux x86-64 Open3D wheel needs glibc 2.35 or newer. For pretrained evaluation, follow the [TUM benchmark guide](https://github.com/johnhenning/slam-lab/blob/main/docs/BENCHMARKS.md). Keep weights and RGB-D data outside Git.

Run `uv sync --locked` from `slam-lab` to return to the default install. This removes the optional group and any unselected extras.

### Which methods can I run?

DA3 estimates camera geometry and depth. The AMB3R-style pipeline uses it for tracking and mapping. Classical RGB-D odometry uses registered depth instead. Choose an integration by its inputs and the evidence available in the [method ledger](https://github.com/johnhenning/slam-lab/blob/main/docs/METHOD_ROADMAP.md).

| Method | Input and integration | Evidence |
| --- | --- | --- |
| AMB3R-style pipeline | RGB, with interchangeable geometry models | Sampled TUM xyz and desk CPU replay |
| Classical RGB-D | Registered color and depth | TUM xyz and desk, including depth outages |
| VGGT-SLAM 2.0 | RGB, isolated bridge | Two short CPU trials |
| OpenVINS | Stereo images and IMU, native bridge | Two complete V1_01_easy replays |
| FoundationVIO | Camera and IMU, external loader | Short EuRoC windows |
| MASt3R-Fusion | External visual-inertial adapter | Fixtures only |
| 2Fast-2Lamaa | LiDAR and IMU, native optimizer | Simulated scans only |
| Voxel-SLAM | Import an existing trajectory | Format validation only |
| Error-state EKF | IMU with asynchronous GNSS updates | Synthetic checks |

Check each bridge's instructions before installing external software. Each adapter has its own prerequisites and validation scope. Use a fresh output directory under `reports/` for each replay. Generate comparison reports locally or use a trusted CI artifact.

## Swap a SLAM method

From the SLAM Lab checkout, list the input profile, alignment, camera stride and required options for each adapter. A listed method may require a separate environment or checkpoint. EuRoC applies the frame limit before camera sampling. FoundationVIO requires at least ten sampled camera frames. The local RGB-D baseline needs only the benchmark dependencies and an extracted TUM Freiburg 1 recording.

```sh
uv run --locked --extra benchmark slam-lab methods
DATA=data/tum/rgbd_dataset_freiburg1_xyz
uv run --locked --extra benchmark slam-lab replay --method rgbd --data "$DATA" --output reports/full-depth
uv run --locked --extra benchmark python -m slam_lab replay --plugin scripts.examples.range_plugin:provide --method near-field --data "$DATA" --output reports/near-field
```

The [near-field plugin](https://github.com/johnhenning/slam-lab/blob/main/scripts/examples/range_plugin.py) ignores returns beyond three metres. Both runs use the same registered depth pairs, evaluator and camera timestamps. Open each run's `results.json`. Confirm the input and ground-truth hashes, protocol and sensor kinds match before comparing pose coverage, trajectory error and throughput. In a local replay on Freiburg 1 xyz, both methods returned 792 poses and scored 790. The baseline had 36.39 mm trajectory RMSE and the plugin had 35.67 mm. A second recording, Freiburg 1 desk, yielded 55.36 mm and 53.39 mm across 573 matched poses. These two trials do not establish a general advantage.

### Add your own method

1. Copy the provider into an importable module. Give the method a unique name, immutable revision and one of the four supported input profiles. Use only trusted plugins. Loading a provider runs local Python code.
2. Have the factory create fresh state from its runtime path, optional calibration rig and JSON options. Implement `push`, `finish` and `close`. Return rigid world-from-camera poses at original camera timestamps. Leave lost poses out. The evaluator reads reference poses after cleanup.
3. Supply the provider with `--plugin` and select the name with `--method`. Pass a local JSON object file through `--config`. For programmatic use, register the factory's method in an independent registry and pass the selected method to replay.
4. Test on identical samples using [the paired regression](https://github.com/johnhenning/slam-lab/blob/main/tests/test_plugins.py). Monocular TUM uses scale-correcting Sim(3). RGB-D and visual-inertial replay preserve metric scale with SE(3). Keep comparisons within the same protocol.

See the [extension guide](https://github.com/johnhenning/slam-lab/blob/main/docs/METHODS.md) for the DA3 launcher and EuRoC sampling rules, and [SLAM API reference](api/slam-lab.md) for signatures. Method selection here applies to offline replay. The live Studio controls remain separate.


## Record a simulation for Rerun

The recorder lives in [robotics-lab](https://github.com/johnhenning/robotics-lab/blob/main/examples/record_robotics.py). Run from the workspace with sibling simulation and visualization checkouts. Use a fresh output path. The corridor recording compares the baseline map with simulated scans after an environmental change.

```sh
cd robotics-lab
mkdir -p reports
uv run --locked --with ../robotics-sim --with ../robotics-viz examples/record_robotics.py corridor reports/corridor.rrd
uv run --locked --with ../robotics-viz rerun rrd verify reports/corridor.rrd
```

For a recorded SLAM trajectory, use the [replay instructions](https://github.com/johnhenning/slam-lab/blob/main/docs/SIMULATION.md). This mode needs SLAM and visualization only.

### Compare one layer at a time

For a complete system comparison, give each approach the same sensor stream and compare coverage, latency and trajectory error. For a numerical solver comparison, freeze the graph, initial poses, residuals and stopping criteria. Changing feature extraction at the same time makes the source of any difference hard to identify.

The following projects are candidates for future comparisons. They are not selectable RoboLab backends.

| Question | Candidate |
| --- | --- |
| How does a feature-based visual system compare with learned tracking? | [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) and [DROID-SLAM](https://github.com/princeton-vl/DROID-SLAM) |
| How much does an IMU help on the same LiDAR route? | [KISS-ICP](https://github.com/PRBonn/kiss-icp) and [FAST-LIO](https://github.com/hku-mars/FAST_LIO) |
| Can a query localize against an existing visual map? | [Hierarchical Localization](https://github.com/cvg/Hierarchical-Localization) |
| How does the backend handle a fixed set of constraints? | [GTSAM](https://gtsam.org/), [Ceres](https://ceres-solver.org/) or [g2o](https://github.com/RainerKuemmerle/g2o) |

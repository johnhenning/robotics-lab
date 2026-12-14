# Compare subsystem methods

Start with a question you can answer on one simulated workload. For example,
how much does trajectory preview improve tracking at the same velocity limit?
Each command below runs locally on CPU. No robot, GPU, model download or
recorded dataset is required. Use Python 3.14 and uv from the root of the
corresponding repository. The first run may install locked dependencies.
The [native scheduler](runtime.md) also requires a C++20 compiler.

## Run from RoboLab

Run `uv run robolab --help` from the `robotics-lab` checkout. For direct
simulation commands such as `studio`, `navigation`, `drive` and `conditions`,
see the [build guide](builds.md#run-the-public-examples). Those commands
use their own output paths relative to the directory where you invoke them.

From a trusted, editable `robotics-lab` checkout with the [sibling projects](quickstart.md), run these commands. The first command queries installed providers and then adjacent repositories using their own locked uv environments. It reports missing packages. Use `ROBOLAB_SLAM_ROOT` for a separate SLAM checkout. Use only source trees you trust. The first warehouse run builds the Rust transport and C++ scheduler.

```sh
uv run robolab methods
uv run robolab run --config configs/controllers.yaml
uv run robolab benchmark --package prediction-lab --methods linear quadratic adaptive
uv run robolab simulate --scenario warehouse --seed 41
uv run robolab run --config configs/warehouse.yaml
```

The last two commands run the closed-loop MuJoCo warehouse. The first uses local guidance and proportional feedback. The second uses interactive guidance and MPC. Both settings change, so this comparison measures the combined effect. To isolate controller choice, keep guidance fixed and vary only `--controller`. Other options include `--noise`, `--dropout`, `--delay` and `--paced`. Run `uv run robolab simulate --help` for choices. The other subsystem workloads run independently on their own fixtures. A planner or estimator benchmark does not replace the live controller.

The `run`, `benchmark` and `simulate` commands print an experiment ID and save a new JSON file under `reports/experiments`. Change that directory with `--store DIR` before the subcommand. Set `FIRST` and `SECOND` to the two warehouse IDs, or paths to the saved JSON files.

```sh
uv run robolab replay --experiment "$FIRST" --frame 100
uv run robolab compare "$FIRST" "$SECOND"
```

Replay reads recorded values. Omit `--frame` to emit the entire log. You can also inspect a navigation log, an exported Studio recording or a standalone benchmark report by path. Frame lookup requires an episode. Comparison shows matching seeds and settings alongside per-run summaries. Unknown settings in older logs are reported as null. Save the `run_config` object from a new warehouse summary as a JSON file to repeat the simulation.

The [controller config](https://github.com/johnhenning/robotics-lab/blob/main/configs/controllers.yaml) selects the package, methods, seed and options. Use a single `method` or a list of `methods`. The [warehouse config](https://github.com/johnhenning/robotics-lab/blob/main/configs/warehouse.yaml) uses the simulation settings directly. Both commands accept YAML or JSON. Standalone subsystem commands accept JSON options only.

## Run a paired trial

From `control-lab`, list the methods, try one controller and compare all three.
Choose fresh output filenames. The CLI creates missing parent directories
and refuses to overwrite results.

```sh
uv run control-lab methods
uv run control-lab run --method pid --seed 17
uv run control-lab compare --methods pid lqr mpc --seed 17 --output reports/control-17.json
uv run control-lab benchmark --seed 17 --repeats 5 --output reports/timing-17.json
```

Open `reports/control-17.json`. Each entry in `runs` contains the method name,
revision, trial index, elapsed nanoseconds, numeric metrics and details.
Look at `rmse_m` beside `rms_velocity_mps` and `saturated_ticks`. Check the
signed errors in `details.error_m` to find where the controller lagged.
The simulated axis tracks a sine wave for 180 ticks at 30 Hz. PID and LQR
receive the next target. MPC has 15 targets of preview. This comparison
includes the value of that preview.

To test sensitivity to observations, create `reports/noisy.json` with the
following JSON, then rerun the comparison with the original seed.

```json
{"noise_m": 0.05, "limit_mps": 1.2}
```

```sh
uv run control-lab compare --methods pid lqr mpc --seed 17 --config reports/noisy.json --output reports/noisy-17.json
```

The position noise standard deviation increased from 1 cm to 5 cm.
The speed limit stayed at 1.2 m/s. Each method starts with fresh state
and receives its own copy of the same options.

## Choose a workload

For each row, run `uv run` followed by the command and `methods` from the
matching repository. The `slam-lab` checkout provides `slam-baselines`.
Metric names ending in `_m` are in metres and `_ms` are in milliseconds.

| Command | Methods | What to check |
| --- | --- | --- |
| `robotics-sim` | `direct`, `brake`, `detour` | MuJoCo corridor. Check `contact` and `reached` before comparing minimum clearance, path length and simulated time. |
| `slam-baselines` | `inertial`, `hold`, `fused` | 50 Hz synthetic inertial motion with noisy position fixes. Compare `rmse_m`, maximum and final errors. Check available fixes in details. |
| `perception-lab` | `fixed-gap`, `standard`, `calibrated` | Two nearby object faces. Read precision and recall with `exact_pair_fraction` and capped centre error. |
| `prediction-lab` | `linear`, `quadratic`, `adaptive` | Compare average and final displacement errors (`ade_m`, `fde_m`), `coverage95` and mean negative log likelihood. Inspect individual scenarios. |
| `robotics-belief` | `raw`, `kalman`, `rts` | Compare `xy_rmse_m` with `coverage_95` and mean normalized estimation error squared. The offline smoother can use future observations. |
| `reasoning-lab` | `reactive`, `wait`, `patient` | Check completed goals and success before comparing elapsed ticks, waits and detours. An abort can look fast. |
| `motion-planning-lab` | `astar`, `dijkstra`, `rrt-star` | Check success before length. The two grid searches use eight headings. The sampled tree permits other directions and can fail within its budget. |
| `control-lab` | `pid`, `lqr`, `mpc` | Compare trajectory errors, speed and saturation on the same noisy axis. |
| `robotics-core` | `hold`, `nearest`, `linear` | Compare time-alignment RMSE alongside coverage and lag. Linear interpolation needs a bracket or an exact sample. |
| `robotics-runtime` | `edf`, `fixed`, `drop-expired` | Native scheduler on one simulated lane. Read misses, drops and control misses with completed-job p99 latency. Finishing exactly at the deadline counts as late. |
| `robotics-bench` | `fifo`, `latest`, `drop-stale` | Bursty sensor queue. Compare on-time fraction, drops and late streaks. Finishing at the age budget is on time. |
| `robotics-viz` | `uniform`, `arc-length`, `adaptive` | Simplify a timed 3D path with the same vertex budget. Compare payload bytes, reconstruction RMSE and maximum error. |
| `robotics-safety` (optional) | `fixed-stop`, `headway`, `braking` | Simulated forward motion toward a stationary obstacle. Read minimum gap and constraint violations alongside travel distance. |

The optional speed-constraint package is available on the Mac mini. Other installations list it as unavailable unless the package is installed or checked out alongside the stack. These one-dimensional trials include sensor outages and do not establish physical robot safety.

For example, from `slam-lab` run the synthetic localization comparison.

```sh
uv run slam-baselines compare --methods inertial hold fused --seed 41
```

For recorded TUM or EuRoC trajectories use the separate
[SLAM replay workflow](estimation.md). Synthetic localization scores
cannot establish camera tracking accuracy.

## Interpret results fairly

- Compare methods within one package with the same seed and configuration.
  Save the experiment ID, package commit, lockfile revision and host alongside
  the report. The configuration hash identifies supplied options only.
- `compare` takes at least two different methods. `benchmark` defaults to all
  methods and three repeats. Set `--methods` to restrict that list.
  Repeats reuse one seed. Run several seeds separately to measure variability
  across scenarios.
- `elapsed_ns` measures the entire method call including simulated workload
  generation. It excludes CLI startup. Distinguish wall time from simulated
  deadlines and episode duration. Use [end-to-end experiments](experiments.md)
  for pipeline measurements.

## Use Benchmarks in Studio

1. Open `/robolab/benchmarks`. In **Method benchmark**, choose an installed
   package and a seed from 0 to 999999.
2. Select one to eight methods. Choose **Run method** for one selection or
   **Run comparison** for several. These runs use local CPU and package
   defaults. They leave the current Studio session and playback position alone.
3. Read the last result's package, seed and experiment ID before comparing
   columns. On narrow screens scroll the table horizontally. A dash means
   the metric was absent. Select **Export JSON** to keep the full result.
4. For saved episode comparisons use the separate [recording controls](replay.md)
   below the panel. If the catalog is unavailable, retry after the service is
   restored. Use the local CLI for custom options and trusted plugins.

## Add a local method

Use the existing `src/control_lab/methods.py` as a working example of the
shared `robolab_methods` contract. Keep the simulation and scoring logic
identical when introducing another controller.

1. In an importable module, expose a zero-argument provider returning one
   `Method(name, description, run, revision)`. Choose a unique lowercase name
   starting with a letter. Digits, hyphens and underscores may follow.
   Bump the revision when behavior changes.
2. Implement `run(seed, config)` with a private random generator and fresh
   state. Validate options, reject unknown keys and separate reference
   values used for scoring from inputs available to the method.
3. Return a JSON object with a nonempty `metrics` object. Each metric needs
   a nonempty string key and a finite number. Encode success as 0 or 1.
   The runner stores additional JSON fields under `details`.
4. Install the provider in the same environment. Pass
   `--plugin module:provider` to `methods` to verify discovery and repeat
   the flag on the comparison invocation. Providers execute Python code
   with the caller's permissions. Only load trusted modules. Studio accepts
   server-registered choices only.

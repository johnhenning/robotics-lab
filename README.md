# robotics-lab

Scenario orchestration and end-to-end robotics integration.

## RoboLab handbook

[Run a headless experiment](handbook/quickstart.md) · [Source map](handbook/architecture.md)
· [API reference](handbook/api/index.md) · [Build the Docusaurus site](handbook/contribute.md)

On the private Mac mini gateway open `/robolab/docs/`. The handbook is
versioned here alongside the integration examples.

## First simulation

Run a seeded traffic experiment, simulate warehouse navigation or inspect a
recording in Studio. From the `robotics-lab` checkout, use Python 3.14,
uv, Git, a C++20 compiler and Rust with Cargo. The [build guide](handbook/builds.md)
also covers using a prebuilt transport wheel.

```sh
uv run robolab --help
uv run robolab drive --modes random --seeds 41 --profiles normal --traffic busy \
  --sensing fusion --output reports/random-41.json
uv run robolab studio --legacy-only
```

The first drive uses simulated sensors at a T-junction. Inspect the outcome,
minimum gap and pose error in the JSON report. To watch the same setup in
Studio, open [Simulation](http://127.0.0.1:8788/simulation) and choose
**Random roads**, **Normal**, **Busy**, **Fusion** and seed **41**.
The public Studio option disables the private warehouse supervisor.
It leaves the driving sensor settings unchanged.

## Development

```sh
uv sync --locked
uv run --no-sync ruff check .
uv run --no-sync ruff format --check .
uv run --no-sync pyrefly check
uv run --no-sync pytest -q
uv build --wheel
```

Import `robotics_lab` from Python 3.14. See [the executable examples](tests/test_baseline.py).
The [integration project](https://github.com/johnhenning/robotics-lab) coordinates
the stack. Keep the package usable without sibling checkouts. Research use only.

## Run the integration fixture

Run `uv run robolab corridor` from a fresh checkout with uv, Python 3.14 and
a C++20 compiler. The [integration lock](stack/uv.lock) pins all public
providers. Keep the output path `reports/corridor.rrd` free. The command checks
60 scripted observations per layout and records the scans in Rerun. The
obstacle moves into the route on the second pass. Prediction, controller
and deadline fixtures run separately. They do not measure performance.
The simulator supplies known poses. The next step is to substitute an
estimator and assess tracking independently of the route decision.

## Record simulation or SLAM replay

The [headless recorder](examples/record_robotics.py) and its integration
tests moved from SLAM Lab at `8147582` under the [MIT license](examples/record_robotics.LICENSE).
Run from this repository with the indicated adjacent checkouts and a
fresh output path. Each command loads only the required sibling packages.

```sh
uv run --locked --with ../robotics-viz --with ../robotics-sim \
  examples/record_robotics.py humanoid reports/humanoid.rrd
uv run --locked --with ../robotics-viz --with ../robotics-sim \
  examples/record_robotics.py corridor reports/corridor-map.rrd
uv run --locked --with ../robotics-viz --with ../slam-lab \
  examples/record_robotics.py replay reports/hybrid.rrd \
  --run ../slam-lab/reports/trial-001 --alignment sim3
uv run --locked --with ../robotics-viz rerun rrd verify reports/humanoid.rrd
uv run --locked --with ../robotics-viz --with ../robotics-sim --with ../slam-lab \
  python -m pytest -q tests/test_record_robotics.py
```

Humanoid-v5 runs with seed zero and zero actions. Its falling body shows
approximate capsule centerlines, joint positions and contact counts.
The corridor recording compares a blue static map with orange MuJoCo
ray returns after moving a box. The green marker tracks the scripted
sensor at 30 Hz. Neither example requires a display or a policy checkpoint.

Replay reads `reference.tum`, `trajectory.tum` and optional
`trajectory_online.tum` from the run directory. Blue shows reference,
green final and orange online poses. Time is seconds from the first
reference sample. Static paths connect across missing poses. Error uses
timestamp matches within 20 ms. Alignment defaults to `none`. The `se3`
and `sim3` options fit each stream separately over the full matched
trajectory, so use aligned results only for retrospective inspection.
Z-up is a display convention. Open a recording with
`uv run --locked --with ../robotics-viz rerun reports/hybrid.rrd`.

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

Run `uv run robolab scheduled edf` or `uv run robolab scheduled fixed` with C++20.
Omit the policy to use earliest deadline first (`edf`).
The scheduled group includes [robotics-runtime](https://github.com/johnhenning/robotics-runtime). The original fixture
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

The beliefs group includes [robotics-belief](https://github.com/johnhenning/robotics-belief).
Run `uv run robolab beliefs` with Rust and
Python 3.14 installed or pass a compatible local robotics-transport wheel
as the first argument. The command prints a fresh output directory. Open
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

## Matched GPU replay

Use the adjacent slam-lab Python 3.14 environment with its development
and benchmark extras and the sibling repositories on main. The comparison
uses slam-lab's remote campaign API. The source revisions for the benchmark
are constants in [the campaign](examples/colab_matrix.py). Check that all
three commits are available locally or reachable on the public SLAM remote.
Only the explicitly listed runtime and transport build inputs go to Colab.

```sh
uv run --project ../slam-lab --no-sync python examples/colab_matrix.py check
```

The check builds and validates a shell plan locally without allocating a GPU.
The following command consumes L4 compute units with the Colab CLI using ADC.
It runs a 40-frame smoke trial, then the direct, flow and flow-with-Rust
presets in forward and reverse order. The six full trials run in fresh
processes with the same TUM fr1/xyz inputs, stride 1, interval 16, TensorRT
MLP, batched graph, C++ scheduler and seed 0. Download, model load and
synthetic warm-up are separate from the timed replay.

```sh
uv run --project ../slam-lab --no-sync python examples/colab_matrix.py run reports/l4-run
```

For an interrupted transfer use the same command with `recover` in place
of `run`. Check Colab usage promptly. A pending transfer deliberately
leaves the owned runtime available until retrieval. Do not edit the setup
or change checkouts before recovery. Raw results stay under reports.

For offline scoring, put the exact TUM sequence in the sibling
`slam-lab/data/tum` directory or pass `--source /path/to/rgbd_dataset_freiburg1_xyz`.
The scorer requires robotics-runtime's updated comparison example and
robotics-bench. It verifies frame hashes, release and dispatch traces,
source pins, trajectories and channel accounting before writing the
score log and interactive Plotly comparison to a fresh directory.

```sh
uv run --project ../slam-lab --no-sync python examples/score_presets.py reports/l4-run/trial-001/artifacts reports/l4-comparison
```

Compare flow with and without Rust to assess the combined change in
decoder scheduling, queueing and copying. Timing also affects which keys
are available for tracking. Compare accuracy as well as latency. The fixed
budget is strictly under 1/30 s from each camera release to online pose,
including the last frame. The separate next-release metric follows actual
camera intervals and excludes the final sample.

See [the cross-repository validation ledger](docs/VALIDATION.md) for timing, accuracy, evidence and limitations.

## Action-driven simulation

Run `uv run robolab navigation reports/run-01 --seeds 7 41 --paced` with Rust and the
optional supervisor installed as described in the [build guide](handbook/builds.md). Omit `--paced` for deterministic offline physics.
Select `--modes original changed traffic crossing` for the four combinations
of a displaced pallet and crossing agent. Each trial starts with noisy local
rays and odometry. No simulated world pose or object identity enters the policy.
A fixed-heading cart registers to rectangular prior walls, tracks interior hits,
predicts motion and issues velocity requests to MuJoCo. Its local heuristic
can misclassify partially observed objects. The visualized map change is a
visible cluster estimate. This is a custom fixture, not a standard navigation score.

The 30 Hz C++ lane includes sensing, Rust transport, estimation, tracking,
decisions, simulated actuation and reference scoring. File writes are excluded.
Simulation advances one tick per callback, even if late. After termination the
lane idles until the 18-second horizon. The log only includes active ticks.
Contacts are latched and the goal tolerance is 13 cm in the estimated frame.
Report true terminal error and clearance alongside completion. Keep the
original scripted runs for comparison.

### Supervised decisions

The local warehouse uses the adjacent private `robotics-safety` project.
Use `--safety legacy` for an original baseline or `uv run robolab studio --legacy-only`
when that package is unavailable. Start [the supervised agent](handbook/planner.md#run-a-supervised-agent)
from this checkout. The second example requires a Mac with the on-device model enabled.

```sh
uv run robolab run --config configs/agent.yaml
uv run robolab run --config configs/apple.yaml
```

## Live simulation and recording replay

With the same toolchain and supervisor as navigation, run
`uv run robolab studio` and open `http://127.0.0.1:8788/`. The default uses
the Rust toolchain. If you already built the transport for this platform,
set `ROBOTICS_TRANSPORT` to its wheel path. The Studio dependency group keeps the standalone
package lightweight. For a public simulation without the private supervisor
use `uv run robolab studio --legacy-only`. See [builds](handbook/builds.md) for
clean installs, dependency updates and native checks.

Start, pause or step the cart. Choose one of the four scenarios and a seed,
then Apply to reset. All live clients share one episode. Speed changes wall
pacing, leaving physics timesteps unchanged. Save run captures a snapshot
in `reports/studio`. Replay runs locally in the browser with an independent
clock, source filter, speed control, timeline and JSON download. To add a
trusted batch of full navigation logs once, use the following command.

```sh
uv run robolab studio --source Testbench --ingest reports/run-01/*.json
```

Use a separate recordings directory for each deployment. The playback JSON
contains frames and metadata. Preserve the original logs separately for full
scheduler traces and machine manifests.

For remote use, configure a trusted Tailscale Serve proxy and supply
`--origin https://your-host.example/robolab` and the corresponding owner login
via `ROBOTICS_STUDIO_OWNER`. Strip the path before forwarding to the loopback
port. The proxy must supply Tailscale identity and preserve Host. Use a
single-user machine and trusted apps on the shared origin. This service is
for simulation only. It contains no physical robot controls.

See the [validation ledger](docs/VALIDATION.md) for the paced trials.

The optional [private gateway](examples/gateway/README.md) mounts this studio alongside other trusted apps on one HTTPS origin.

See [interactive experiments](docs/STUDIO.md) for execution targets, actuator controls, and paired sensor previews.

## Unified CLI

Use `uv run robolab --help` from the checkout. The `robolab` and
`robotics-lab` entry points are aliases. Supply paths relative to the directory
where you run the command. The simulation commands select locked dependencies
from the stack project directly through uv. They require no shell scripts.
Set `ROBOLAB_STACK_ENV` to use a separate environment for a concurrent run.

```sh
uv run robolab check install
uv run robolab check driving
uv run robolab conditions reports/ant.json --tasks ant --cases stock --count 2
```

For subsystem experiments, discovery checks installed providers first, then
invokes adjacent packages with uv. A missing provider appears as unavailable.
Use `ROBOLAB_SLAM_ROOT` to point to an alternate SLAM checkout.

```sh
uv run robolab methods
uv run robolab run --config configs/controllers.yaml
uv run robolab simulate --scenario warehouse
uv run robolab run --config configs/warehouse.yaml
```

The `simulate`, `run` and `benchmark` commands record experiments in
`reports/experiments`. The warehouse examples above use the private supervisor.
See the [method guide](handbook/methods.md) for frame replay, comparison and extension instructions.

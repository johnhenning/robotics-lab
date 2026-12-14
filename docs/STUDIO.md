# Interactive experiments

Run the CLI examples from `robotics-lab`. Use `uv run robolab studio --legacy-only`
to start the public Studio locally, or `uv run robolab studio` with the
[private supervisor](../handbook/builds.md#run-a-supervised-simulation).
Open [Simulation](http://127.0.0.1:8788/simulation).

Select **Live → Run on**, choose a machine and environment, and press **Load**.
The banner shows the machine that actually owns the current simulation.
The Mac hosts the page, controls the pacing, and stores any snapshots. With
Testbench selected, the SSH worker performs the physics and controller steps.
Browser parameters are never used as shell commands. A disconnected worker
ends the episode. Reset to reconnect or load Mac mini. Sending the next step
and waiting for a reply adds network latency. Tick compute measures worker
time only. Each live episode is shared by everyone with control access.

## Environments

* For a [driving experiment](../handbook/studio.md#drive-through-traffic),
  choose Random roads, seed 41, Normal, Busy and Fusion. The vehicle uses
  simulated sensors. Toggle Truth to compare with the simulator's reference.
* Warehouse is the custom range-sensor task. Select scenario, goal lane, speed
  limit in m/s and seed, then Apply. The baseline uses the center goal and
  1.05 m/s cap. Alternate settings can cause contact or timeout.
* Gymnasium MuJoCo [Humanoid](https://gymnasium.farama.org/environments/mujoco/humanoid/),
  [Ant](https://gymnasium.farama.org/environments/mujoco/ant/) and
  [Swimmer](https://gymnasium.farama.org/environments/mujoco/swimmer/) use v5
  and the installed defaults. The renderer projects the capsule and sphere
  geometry from the physics engine. Select passive, a one-Hz sine input
  with per-joint phase offsets, or a 150 ms pulse on the first joint.
  Effort scales the actuator range and has no effect for passive input.
  The three diagnostic signals are open loop. See below for trained Humanoid policies.
  One displayed tick aggregates the nearest whole number of environment steps
  to 1/30 second, at least one. Reward is summed over that tick.
  Open-loop trials stop at environment termination or 450 displayed ticks.
  These diagnostics do not establish locomotion or benchmark performance.

## Optional fixed testbench

Install the same sibling projects, native transport wheel, Gymnasium and MuJoCo
into a Python 3.14 environment at `~/.robotics-lab/studio/.venv` on a trusted
SSH host. Copy `worker.py`, `navigation.py`, `policies.py` and `worker.sh` from examples next
to it. Install robotics-sim with `robotics_sim.geometry` before updating the worker. Test the login and verify its SSH host key before running
`uv run robolab studio --testbench my-ssh-alias`. Without the flag only local
execution appears. The worker uses stdin and stdout. It has no web listener.
Keep all datasets, credentials, and generated artifacts outside Git.

## Private sensor playback

To render local research previews from trusted TUM RGB-D folders and a EuRoC
archive with mav0 at the root, use the following optional overlay.

```sh
uv run --locked --with numpy==2.5.5 --with pillow --with imageio-ffmpeg==0.6.0 \
 python examples/previews.py reports/previews \
 --tum ../slam-lab/data/tum/rgbd_dataset_freiburg1_{desk,xyz} \
 --euroc data/euroc/V1_01_easy.zip --sequence v1-01-easy
uv run robolab studio --previews reports/previews
```

The Datasets player shows paired, downsampled 10 Hz previews for inspection.
TUM uses nearest RGB and depth samples at each preview time. Depth is
visualized from red to blue with saturation at five metres and missing pixels
in black. EuRoC shows the stereo pair at the nearest camera timestamp.
Both are lossy H.264 previews. Use the full resolution originals and timestamps
for scientific evaluation. Keep previews private under the source terms.
Data sources are [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset)
and [EuRoC MAV](https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets).
The tested EuRoC archive matches the checksum in slam-lab docs/EUROC.md.

## Research console

Use `uv run robolab check studio` with the supervisor installed.
The regression runs locally, simulates five controller choices,
checks recording round trips and tests dropout, edits and articulated bodies.

Warehouse experiments on the Mac support per-ray dropout, range noise,
extra actuation lag, deterministic pallet placement and manual interventions.
A manual step overrides the next applied velocity once. It consumes a queued
action. The next tick returns to the controller. Apply resets the shared run.
The SSH baseline can omit new diagnostics. Testbench configuration stays fixed.

The map uses estimated world XY hits with 20 cm cells. Only occupied interior
cells appear in the trace. A* treats unknown as free and adds pose spread
to its margin. The existing local planner still drives the simulation. Forecast
risk assumes a constant requested velocity and a 47 cm combined disc radius,
even for non-circular returns. It is an uncalibrated diagnostic. NEES uses
the reference after control. It does not update the controller or estimator.
PID, clipped finite-horizon LQR and bounded 12-step MPC operate independently
per axis followed by the shared speed cap. These are simulated integrator
models. No physical controller is connected.

Snapshot IDs identify saved prefixes. A run ID ties frames together across
pages. Warehouse ticks are 30 Hz, stamp_ns uses simulation time, XY is in
metres, covariance in square metres and action and applied in m/s. The stages
field is in milliseconds. Per-frame wall timings are not deterministic.
For fixed-release scheduling tests use `uv run robolab navigation` with
`--paced`, as in the [headless trials](#headless-interaction-trials).

The active reason explains the final decision, including a yield or brake.
The JSON advisory preserves the original two-input reasoning rule and task
records the parallel reactive tree. This tree observes a single destination
with a recovery budget covering the full episode and cannot override control.

## Humanoid feedback policies

On a trusted host with the Studio overlay installed, fetch the two pinned MIT
checkpoints and keep their licenses with the numeric actors. From robotics-lab
use the following commands.

```sh
uv run --locked --with numpy==2.5.5 python examples/fetch_policies.py data
uv run robolab studio
```

Choose **Live → Humanoid-v5 → Policy**, select a target, then press **Load**
and **Start**. TQC is the initial choice when installed. PPO is an earlier
training checkpoint. The passive, pulse and sine inputs remain available for
comparison. Policy inference runs on the selected machine at every environment
step. Effort scaling applies only to open-loop actuation. These actors use
simulator state and are limited to the standard Gymnasium task.

* [Cloud-Hanh TQC](https://github.com/Cloud-Hanh/humanoid-tqc/tree/77a807566ae929091a6a72183281e06dd669cee3)
  uses a 348-element input, frozen VecNormalize mean and variance, two 512-unit
  ReLU layers and an action mean squashed to the native 17 actuator bounds.
* [Hwihwa-Lab PPO on Hugging Face](https://huggingface.co/hwihwalab/neuromotion-humanoid-v5-ppo/tree/87f07b2eaf765844abe69db5e9fa8e58dcadde0e)
  uses raw observations, two 64-unit tanh layers and a clipped Gaussian mean.

The importer checks SHA-256 before interpreting either archive. It reads fixed
tensor layouts without executing pickled code. Numeric-only NumPy inference
avoids JAX and PyTorch in the real-time worker. Pinned offsets and hashes
are specific to these releases. Replacement checkpoints require a new
conversion and evaluation. Set ROBOLAB_POLICY_DIR to override the data root.
Install the same `policies.py`, worker and numeric assets on both hosts. Copy
both `actor.npz` and `LICENSE` under each worker's
`data/humanoid-{tqc,ppo}` directory. The default data root is one level above
the directory containing policies.py. Restart the server after installing.
A worker missing the requested model rejects the new run.

Trained runs use the native 1,000-step limit or the environment's earlier
termination. At default settings each displayed frame combines two steps.
The control inspector reports cumulative reward, displacement and total
inference time for that tick. Recordings retain the source revision and actor
digest. Offline comparison uses the Studio overlay and a fresh report directory.

```sh
OPENBLAS_NUM_THREADS=1 uv run --locked --with ../robotics-core/native \
 --with ../robotics-core --with ../robotics-sim --with ../robotics-belief \
 --with ../perception-lab --with ../prediction-lab --with ../reasoning-lab \
 --with ../control-lab --with ../motion-planning-lab \
 python examples/evaluate_policies.py reports/humanoid-01
```

## RGB-D point clouds

For the existing TUM Freiburg 1 previews, run this alongside perception-lab
with its rgbd extra. Use a fresh destination. Keep generated data private.

```sh
uv run --locked --with ../perception-lab --with numpy==2.5.5 --with pillow \
 python examples/depth_replay.py reports/previews reports/previews \
 ../slam-lab/data/tum/rgbd_dataset_freiburg1_{desk,xyz}
```

The exporter samples the same 10 Hz timeline and nearest timestamps as
previews.py. It reads the raw registered PNG pairs. The compact RDC1 format
holds camera-frame XYZ in millimetres and RGB for every eighth pixel along
each axis, excluding missing returns and depth beyond 5 m. See
[TUM file formats](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats)
for intrinsics and depth scale. This approximation omits lens distortion and
motion compensation. The viewer reports the actual depth minus RGB timestamp
difference. Keep the .cloud directory alongside its matching JSON and MP4.

## Headless interaction trials

Run the original local controller and compare the experimental
interaction rule on the same simulation seeds. These commands use
the supervisor. Add `--safety legacy` for the public baseline.

```sh
uv run robolab navigation reports/local --modes crossing --seeds 503 812 816 --obstacle seeded
uv run robolab navigation reports/interactive --modes crossing --seeds 503 812 816 --obstacle seeded --guidance interactive
uv run robolab navigation reports/wait --modes crossing --seeds 41 --paced --spin-ns 500000
```

When the local planner requests yield, interactive guidance predicts the
closest approach of moving tracks over 1.5 s with the cart stopped. A
predicted overlap on two successive ticks can trigger a short X-axis maneuver. It checks visible
returns and estimated clearance in each direction and favors its previous
direction when still viable. After 72 cm it ranks both sides again.
A persistent conflict can trigger another maneuver. The constant-speed
projection is approximate. It omits actuator dynamics, acceleration,
occluded surfaces and unseen tracks. Contacts and timeouts remain possible.
The accompanying A* comparison expands occupied surfaces into unobserved
space. A* has no control authority. The original planner remains the default.

The independent spin option uses shorter sleeps near each release and a
bounded final busy wait. Zero retains the original scheduler. Report CPU
time and tail latency along with deadline misses. Web playback uses a
different clock.

## Check interaction regressions

From the integration repository, run the crossing and late-detour cases locally.
The local baseline contacts the reversing obstacle on seed 503. Interactive
guidance clears the lane. Passage memory should resolve both later timeouts
on seeds 925 and 932.

```sh
uv run --locked --with ../robotics-core/native --with ../robotics-core \
 --with ../robotics-sim --with ../robotics-belief --with ../perception-lab \
 --with ../prediction-lab --with ../reasoning-lab --with ../control-lab \
 --with ../motion-planning-lab examples/check_interactions.py
```

# Run a simulation in Studio

For a new checkout, first [build and run the stack](./builds.md).

Open `/robolab` and select **Simulation**. Check the source above the page
title before using the controls. All robot commands act in simulation.

For setup, see the [quickstart](quickstart.md). To inspect a run without
changing the shared session, open [Recordings](replay.md).

## Choose an experiment

Use these paths on the private gateway. On a standalone Studio server,
drop the `/robolab` prefix. Opening a page leaves the running simulation
alone. A setup page shows the available settings until you choose **Load**.

| Simulation page | What to try |
|---|---|
| `/robolab/simulation/warehouse` | [Follow a cart through a crossing](#follow-a-warehouse-crossing) and inspect its safety decisions. |
| `/robolab/simulation/driving` | [Compare sensing modes](#drive-through-traffic) on the same road. |
| `/robolab/simulation/locomotion` | [Change the robot, policy or payload](#try-an-articulated-robot) and compare motion. |
| `/robolab/simulation/grasping` | [Transfer a block](#compare-tabletop-policies) with the simulated SCARA arm. |
| `/robolab/simulation/vla` | [Run a language-conditioned policy](#try-smolvla-on-libero-spatial) on a simulated Franka Panda. |

The first four pages share one live episode across all browsers. **Pause**
affects everyone. **Load**, **Apply and reset** and **Reset** replace the
episode. Save it before switching. **VLA policies** has a separate shared
job and timeline. Resetting either simulation leaves the other running.

## Drive through traffic

In **Simulation → Live**, save any work you want to keep. Pick **Random roads**,
**Normal**, **Busy** and **Fusion**, set seed **41**, then choose **Load**
and **Start**. The Mac mini runs the experiment. This seed takes you to a
T-junction. Pause as the light turns green and check whether the crossing
is clear before the car accelerates.

| Environment | What to investigate |
|---|---|
| City intersection | Does the driver keep yielding to people after the light turns green? |
| Highway traffic | When does the car find a gap to pass the slower truck? |
| On-ramp merge | How does the car adjust its speed to join the right lane? |
| Pedestrian crossing | Can the car detect a walker and yield without a traffic light? |
| Sudden braking | Compare the estimated lead speed and commanded braking as traffic slows. |
| Random roads | Change the seed for a four-way junction, either orientation of a T-junction, a crossing, a ramp or a two- or three-lane motorway with passing or braking traffic. |

Random roads samples a single road segment with traffic. It varies lane
width (3.2–3.9 m), junction position, ramp geometry and incident timing.
Keep the same seed to repeat the layout while you change sensing, driver
or traffic. **Cautious** lowers the desired speed and increases following
time. **Busy** adds traffic.

### Trace a decision back to its inputs

1. Pause the drive or open a saved recording. Use **Top** or **3D**.
   Turn off **Truth** to see the estimated scene. Toggle **LiDAR**,
   **Tracks**, **Route**, **Forecasts** and **Labels** independently.
2. In **Perception**, inspect the panoramic RGB image and laser returns.
   Select a track, then open **Prediction** at the same tick. Look for
   its projected positions 0.5, 1 and 2 seconds ahead. An increasing age
   means the filter is extrapolating after missing a measurement.
3. Check **SLAM** for reflector fixes and **Belief** for uncertainty.
   Inspect **Reasoning**, **Planning** and **Control** for the decision,
   route and next command. Turn on **Truth** to compare with the simulator.
   Clearance is an evaluation metric over simulated footprints.
4. Save the drive. Repeat with **Camera off** or **LiDAR off**. Both
   simulate a complete stream outage from launch. The controller brakes
   and waits, so a timeout is expected. **Oracle · truth** runs the
   previous ideal-state driver. Compare the recordings in **Benchmarks**
   at the same timestamp. Older recordings retain their original inputs.

### Reproduce a traffic experiment

From the `robotics-lab` checkout, run one drive using the same configuration
as the Studio example. The commands use the locked Studio environment
and leave the shared session unchanged.

```sh
uv run robolab drive --modes random --seeds 41 --profiles normal --traffic busy \
  --sensing fusion --output reports/random-41.json
```

For a sensor outage comparison, use a fresh output file and set
`--sensing fusion camera-off lidar-off`. To test the complete integration
and compare the two driving policies over 192 drives, run the following.

```sh
uv run robolab check driving
uv run robolab drive \
  --modes city highway merge crosswalk braking random --seeds 41 42 43 44 \
  --profiles normal cautious --traffic standard busy --sensing fusion oracle \
  --output reports/driving.json
```

Compare completion, gap and braking across paired runs. Position RMSE
uses the estimated and reference XY positions. One-second forecast error
uses a one-to-one match at prediction time, then measures distance to the
same actor 30 ticks later. Check match counts alongside error. Unmatched
objects contribute no error sample. Worker timing includes snapshot
conversion and excludes the browser, network and real-time scheduler.

### How the driving stack works

The [simulator](https://github.com/johnhenning/robotics-sim/blob/main/include/robotics_sim/driving.hpp)
advances a bicycle model and scripted actors at 120 Hz. Every 30 Hz tick,
a [sensor rig](https://github.com/johnhenning/robotics-sim/blob/main/include/robotics_sim/road_sensors.hpp)
renders a 512×48 panoramic RGB image and measures 720 planar LiDAR ranges
up to 65 m with noise, occlusion and dropout. Wheel speed and heading
are noisy too. The car starts with a known launch pose and road map.
It aligns anonymous reflector returns to a known grid. This is localization
against a prior map. It does not construct a map of an unknown city.

The [native pipeline](https://github.com/johnhenning/robotics-lab/blob/main/bodies/include/robolab/road_stack.hpp)
groups laser returns by measured paint color and distance, reads signal
pixels, filters positions and velocities, forecasts motion and checks
gaps. The planner uses road geometry and estimates to choose a maneuver
and track its route. It uses the same motorway policy across passing and
braking trials. Python configures experiments and receives [snapshots](http.md#driving-frames).
Reference positions, IDs and light states are available for display and scoring.

These synthetic scenes use simple colors, rectangular footprints and a
rule-based driver. Occlusion can break track identities. The risk display
estimates proximity along a straight projection of current motion, so it
can miss conflicts during turns and lane changes. Results describe this
simulator only.

## Follow a warehouse crossing

1. Open **Simulation**. On a narrow screen use the workspace selector
   below the header to change pages.
2. Choose **Mac mini** under **Run on** and **Warehouse** under
   **Environment**. Choose **Warehouse crossing**, **Center** for the
   goal lane, **1.05 m/s** for the speed limit and **41** for the seed.
3. Choose **Load** or **Apply** to start a fresh episode with those
   settings. If they already match, use **Reset** for a fresh run.
   Save the current run first if you want to keep it.
4. Select **Start**, then **Pause** as the cart approaches the crossing.
   Choose **Top** and turn on **LiDAR**, **Route**, **Forecasts** and
   **Prior map**. Use **Step one frame** to advance a single tick.
5. Visit **Perception**, **Prediction**, then **Reasoning**. Match the
   track number to its forecast and any yield decision. Check the frame
   number each time. **Resume** continues from the paused state.

At 1× the cart targets 30 ticks per second with ten simulation substeps
per tick. The speed selector changes wall-clock pacing from 0.25× to 2×.
The physics timestep stays fixed. The run ends on goal, contact or an
18-second simulation timeout. The live timeline shows progress. To go
backwards, [save and replay](replay.md) the run.

## Choose an inspector

The workspace links share one simulation or recording cursor. **Datasets**
has an independent video clock. Some inspectors need the warehouse cart.

| Page | What to check |
|---|---|
| **Mission control** `/robolab` | Confirm worker, seed, decision and estimated distance to goal. For a body, check step count and reward. |
| **Simulation** `/robolab/simulation` | Check simulator reference positions against the scene. These are evaluation values. |
| **SLAM** `/robolab/slam` | Compare the yellow estimated path with the blue reference trail. This cart localizes against prior walls with fixed heading. |
| **Perception** `/robolab/perception` | Inspect displayed scan returns, occupied cells, track centers and movement labels. |
| **Prediction** `/robolab/prediction` | Check each track at 0.25, 0.5 and 1 second. Peak overlap is an experimental, uncalibrated estimate. |
| **Belief** `/robolab/belief` | Compare actual pose error with estimated XY uncertainty. NEES measures error relative to covariance using simulator truth. |
| **Reasoning** `/robolab/reasoning` | Follow the final decision, reason and recent transitions. The parallel behavior tree records its own action without controlling motion. |
| **Planning** `/robolab/planning` | Follow the dashed active waypoint. Green A* shows an alternative path over observed occupancy and has no steering authority. |
| **Control** `/robolab/control` | Compare requested XY velocity with the velocity applied this tick. For a trained Humanoid, inspect return, forward travel and inference time. |
| **Runtime** `/robolab/runtime` | Look for late paced ticks and compare response time with the tick budget. |
| **Datasets** `/robolab/datasets` | Step through installed paired sensor previews and inspect available 3D frames. |
| **Benchmarks** `/robolab/benchmarks` | Compare the current history with a saved recording through the same simulation time. |
| **Compute** `/robolab/compute` | Verify the execution target and run ID. Server CPU and load describe the orchestrator. Remote utilization is unavailable. |

## Change a method in Studio

Select **Live**, **Mac mini** and a **Warehouse** scene. Save the current
run first. In an inspector choose a method under **Live warehouse**. Visit
other inspectors to change several stages together. **Apply and reset**
starts a shared episode with the whole set. Check **Active** and step
forward. The worker confirms the selected methods on every observation.
The Testbench and articulated simulations have different capabilities.

| Inspector | Methods that change the warehouse episode |
| --- | --- |
| Simulation | C++ (default) or Python implementations |
| SLAM | Median or trimmed mean wall registration |
| Belief | Gaussian or robust measurement updates |
| Perception | Standard, noise-calibrated or fixed-gap segmentation |
| Prediction | Adaptive, linear or quadratic track forecasts |
| Planning | Reactive or pass-memory detours and a crossing response |
| Reasoning | Baseline or search agent with a supervised command gate |
| Control | Baseline, gentle, PID, LQR or MPC and safety mode |

The pose update changes the mean used for world coordinates and the
covariance used for planning clearance. Try disabling all range returns
from the initial frame and check the localization decision. The risk
estimate and A* path are diagnostics. The reactive planner uses track
forecasts directly. Moving actors may still make contact.

### Compare C++ with Python

Start with **Simulation** and select the implementation before applying
the episode. Save a run, switch implementation and reuse the same seed.
Inspect **Belief** at the same tick. Each new frame includes the accepted
wall fixes, normalized innovation scores (NIS), planning margin and
localization decision. A margin of 0.2 m or more requests relocalization
and stops automatic motion. The simulator reference enters the NEES
evaluation after the request is computed.

The default warehouse runner submits one observation to the C++
[pipeline](https://github.com/johnhenning/robotics-lab/blob/main/native/include/warehouse/pipeline.hpp).
Registration, belief, tracking, mapping, forecasts, interactive routing,
lookahead, velocity control, supervision and shadow diagnostics exchange
native data directly. The binding releases the Python interpreter lock
until it returns a trace and the gated command for the next physics step.
A manual intervention can replace that command before the next step.

Python configures each episode, drives the MuJoCo fixture and Rust
transport, scores against the reference and records the result. Selecting
a model explicitly adds a Python callback only at eligible detour choices.
The classical controller has no Python callback inside the pipeline.
The reference backend keeps the original Python algorithms available.
A missing native module raises an error when C++ is selected.

From the parent workspace with the integration environment installed, run

```sh
uv run python robotics-lab/examples/benchmark_backends.py
uv run python robotics-lab/examples/check_uncertain_crossing.py --backend both
```

The first command checks agreement frame by frame and measures unpaced
processing time. On the Mac mini, each backend completed eight runs and
3,216 measured frames. Median handler time was 0.23 ms for C++ and 1.74 ms
for Python. The p95 values were 0.26 and 1.95 ms. These times exclude
dispatch and network latency. In two separate paced runs at 30 Hz, both
implementations met all 807 frame deadlines. Four Python callbacks and
zero C++ callbacks exceeded the 15 ms processing budget.

The second command changes sensor noise,
dropout, delays and pallet positions in 11 cases. On each backend five
reached the goal, five timed out with partial observations and the fully
blind cart stayed parked. No contact occurred in this set.

From the integration checkout, append `--backend python` to
`uv run robolab simulate` or to the model mission command below.
The selected backend travels in the run configuration and each new
warehouse frame. Older recordings may lack that field.

### Reproduce moving actor contacts

Use the shared workspace to replay ten failures from a separate 56-run
stress sweep. That sweep used the legacy gate and included 33 goals, 13
timeouts and ten contacts. The replay fixes noise at 0.03 m and runs
each layout with pass memory both off and on. Seeds 925 and 932 test
noise alone. Seeds 503, 925 and 932 add 25% beam loss and three ticks
of command delay.

```sh
uv run python robotics-lab/examples/check_crossing_contacts.py
uv run python robotics-lab/examples/check_crossing_contacts.py --backend python
```

| Supervision | Perception | Contacts | Goals | Timeouts |
| --- | --- | ---: | ---: | ---: |
| Legacy | Standard | 10 | 0 | 0 |
| Supervised | Standard | 8 | 0 | 2 |
| Legacy | Calibrated | 0 | 8 | 2 |
| Supervised | Calibrated | 0 | 5 | 5 |

These cases were selected because the legacy configuration failed.
They cannot estimate a general contact rate. Check `closest_actor_m`
and `stopped_in_last_12`. A moving actor can enter a stopped cart's
footprint. Stopping alone cannot resolve every crossing.

### Extend the warehouse loop

Each package owns its algorithm headers. The integration checkout builds
`native/` against installed header wheels with C++20 and pybind11.
Start in `native/include/warehouse/pipeline.hpp` for the call order,
`sensing.hpp` for observation processing and `gate.hpp` for delayed
commands. Add a configurable method to `WAREHOUSE_METHODS` in
`src/robotics_lab/warehouse.py`, its native implementation to the owning
package and its Python reference to the matching component. Update the
Studio control labels in robotics-viz. Keep simulator truth outside
`Pipeline::step`.

After [refreshing the provider pins](./builds.md#change-a-provider), run
the standalone C++ tests, warehouse integration check and full trace comparison
from the `robotics-lab` checkout with the supervisor installed.

```sh
uv run robolab check native
uv run robolab check warehouse
uv run robolab check parity
```

The comparison blocks imports of the individual extension modules and
pairs the two implementations on the same seeds, manual overrides,
geometry edits, sensor loss and stale commands. It checks decision
evidence, commanded and applied velocities, and diagnostic values.

### Run a separate benchmark

**Benchmark only** runs a separate seeded CPU experiment for the current
page. Choose a package, check methods and select **Run comparison**. The
browser remembers the last valid selection for each package. Use **Export
JSON** to save metrics. On Runtime, Compute and Datasets these experiments
compare scheduling, queue behavior or path simplification. They leave the
active scheduler, replay timeline and remote workers unchanged.

## Inspect a supervised decision

On **Mac mini**, choose **Warehouse crossing**. Set **Reasoning** to
**Search agent** and choose **Apply**. The agent requires **Supervised**
safety. Start the episode and pause near the moved pallet. On **Reasoning**,
open the tool evidence to inspect estimated progress, scan health, the route
and any wait or detour costs. In **Control**, check the requested and
applied velocities and the limiter reason. Both pages follow the same
simulation clock. Save a snapshot, then scrub the recorded frames to find
the first hold or replan. The [CLI tutorial](planner.md#run-a-supervised-agent)
includes an offline Apple model whose recordings can also be imported.

To test a blocked request, set ray dropout to 100%, apply the settings
and step once using **+X**. A manual request of 0.6 m/s should produce a
zero target with `invalid-range`. The original **Legacy** setting keeps
the earlier short-range check for comparison. Other workers, body tasks
and old recordings may lack an audit.

## Swap Python model providers

Use [the model mission](https://github.com/johnhenning/robotics-lab/blob/main/examples/model_mission.py)
from the `robotics-lab` directory after the [stack setup](quickstart.md).
The script runs an unpaced, supervised MuJoCo episode. It uses
[Pydantic AI](https://pydantic.dev/docs/ai/models/overview/) and the
provider Python libraries. Its script lock installs the SDKs. A cold native
build also needs Cargo and a C++ compiler.

### Test without credentials

```sh
ROBOLAB_MODEL_PROVIDER=test uv run examples/model_mission.py
```

The simulated provider always proposes `replan` when the planner has an
open detour. This verifies the integration without measuring model quality.
The script prints the experiment ID and the path to the replay JSON.

### Use your ChatGPT plan

```sh
ROBOLAB_MODEL_PROVIDER=chatgpt uv run examples/model_mission.py
```

On the Mac running Python, approve **RoboLab** in the browser within three
minutes. This uses [Sign in with ChatGPT for local apps](https://developers.openai.com/siwc/token-sharing-open-source)
and requires an eligible account with plan usage enabled. Each invocation
requests a new sign-in. The provider uses an available Sol model or the
first visible entry in the account catalog. Set `ROBOLAB_MODEL_NAME` to
choose a specific available model. The script stops if sign-in fails.
It never falls back to API billing.

Only registration metadata and an account fingerprint persist in
`~/.config/robolab/chatgpt.json`. Authorization tokens remain in memory.
Use the browser on the same POSIX machine as the script so the local
callback can complete. Never paste a sign-in URL or credentials into Studio.

### Use an API provider or inject your own

In a trusted Python environment, set `ROBOLAB_MODEL_PROVIDER` to
`openai` or `anthropic`, set `ROBOLAB_MODEL_NAME` to the model identifier,
and configure the corresponding `OPENAI_API_KEY` or `ANTHROPIC_API_KEY`
outside source control. Run the same script. These options can incur API
charges. [Eligible Claude plans](https://support.claude.com/en/articles/17154008)
can supply credits to a linked Console organization. A Claude chat login
alone does not authorize this application.

To plug in another model, construct a
[`ModelPolicy`](https://github.com/johnhenning/reasoning-lab/blob/main/src/reasoning_lab/models.py)
with an initialized Pydantic AI model supporting structured tool output.
Pass the policy to `run_mission` in the example and close it with the
context manager. Supply only a public identifier as the model name.
The provider receives the two wait and detour costs, distance to the goal
and elapsed wait ticks. It may choose `hold` or `replan`. The controller,
manual override handling and planar gate remain local.

### Compare local decision models

Start a local [System One server](https://ollama.com/blog/ollama-now-supports-jev-style-decision-models)
with the named model installed. From the integration checkout run

```sh
ROBOLAB_MODEL_PROVIDER=system-one ROBOLAB_MODEL_NAME=tev1:0.8b \
  uv run examples/model_mission.py --compare
```

For a different local port set `ROBOLAB_MODEL_URL` to the loopback origin.
The default is `http://127.0.0.1:11434`. Use a local model that supports
typed choices. The Python SDK sends no API key on this route.
The paired experiment uses seeds 41, 77, 137 and 503 in both the moved
pallet and crossing scenes. It saves all 16 recordings and a paired summary
under `reports/experiments`. Each model episode delegates at most four
decisions, then uses lookahead. Check `policy_calls` and `fallback_choices`.
On a recorded policy frame the inspector shows the two probabilities and
provider confidence when available. Confidence scales differ between models.

To test the [individual decision requests](https://github.com/johnhenning/reasoning-lab/blob/main/examples/compare_decisions.py),
switch to the reasoning-lab checkout first.

```sh
cd ../reasoning-lab
uv run ./examples/compare_decisions.py --model tev1:0.8b --output reports/decisions-41.json
```

Only the paired local simulation and single test runs are key-free by
default. For a single hosted decision mission, use `typesafe`,
`openai-decisions` or `google-decisions` with the corresponding
`TYPESAFE_API_KEY`, `OPENAI_API_KEY` or `GOOGLE_API_KEY` outside the
checkout. These APIs can incur charges. The hosted comparison script
requires a separate opt-in. ChatGPT plan sign-in uses Responses.

### Read the local decision benchmark

On the Mac mini, two seeded sweeps (41 and 503) gave each model 268
detour decisions via Pydantic AI and Ollama 0.40.22. Each received the
classical agent's two estimated costs, distance and wait age. Match rate
measures agreement with the lower-cost choice, favoring replanning on ties.
The two sweeps share a cost grid. They vary distance and observation order.

| Local model | Matches | Median ms | p95 ms | Over 33.33 ms |
| --- | ---: | ---: | ---: | ---: |
| Tev1 4B Q4_K_M | 268 | 173.23 | 178.85 | 268 |
| Tev1 0.8B BF16 | 251 | 25.36 | 56.79 | 58 |
| Laya 421M typed BF16 | 158 | 24.17 | 28.43 | 0 |
| Kev 0.8B MXFP8 | 110 | 19.25 | 57.46 | 23 |

The reference step took 0.0034 ms at the median. The model times measure
the additional Python call with HTTP transport, excluding one warmup per
sweep and session setup. Kev always replanned and Laya always held.
Both Tev1 variants reproduced the reference trajectories on the eight
paired MuJoCo scenarios. All reached their goals under the four-call
limit. Keep the local planner on the real-time path. These observations
do not establish that a model can estimate costs or operate independently.

### Challenge a decision model

From the reasoning-lab checkout, with the local model running, try

```sh
uv run ./examples/challenge_models.py --base-url http://127.0.0.1:11434 \
  --model tev1:4b-q4_K_M --seed 41 --order both --output reports/challenge-41.json
```

The model sees noisy blockage observations, a prior, a detour duration,
a wait budget and a deadline. It must estimate the costs itself. Halfway
through, the prior and measurement noise change. The score is the mean
elapsed ticks plus any missed-deadline penalty over 64 cases. Lower is
better. Eight forced replans are included in the score. Flips count only
the 56 choices made with both options available.

| Seed 41 | Hold listed first | Replan listed first | Flips |
| --- | ---: | ---: | ---: |
| Posterior with known observation law | 7.28 | 7.28 | — |
| Classical lookahead | 9.08 | 9.08 | — |
| Tev1 4B | 10.34 | 11.47 | 42 |
| Tev1 0.8B | 10.81 | 11.14 | 9 |
| Laya | 10.47 | 10.47 | 0 |
| Kev | 10.34 | 10.34 | 0 |

On seed 503 we tested the reversed order first and then repeated it as
a control. Listing the other option first changed 40 of 56 decisions for
Tev1 4B and 13 for Tev1 0.8B. Repeating the same order reproduced every
choice and probability. Check both orders before drawing conclusions
from a model's score on a single presentation.

We also averaged the two hold probabilities and tried deferring to
lookahead when the choices disagreed. Across six model and seed pairs,
averaging beat the better single order once, and deferral beat it twice.
The posterior baseline had the lowest cost on each seed. Both strategies
use two model calls for each eligible decision.

### Inspect decisions

Open the JSON file or [import the run](replay.md). Inspect **Reasoning**
and **Control** at the same frame. The `agent.model` snapshot contains
the provider, public model name, status, cumulative calls, limit and token
counts. The decision reason distinguishes a model selection from local
lookahead. After four choices the local agent handles further detours.
A malformed response or timeout requests a hold and disables new inference
for the episode. The local recovery rules still apply. Scrubbing an existing
recording causes no model requests.

## Change one variable

Choose **Original layout** for the prior pallet position, **Moved pallet**
for a static change, **Crossing traffic** to add an agent to the original
layout or **Warehouse crossing** for both changes.

On the Mac mini, expand **Warehouse experiments**. Try changing **Ray
dropout** from **Off** to **25%**, leaving the seed fixed. Choose **Apply**
and watch the return count in Perception and spread in Belief. Dropout
removes individual rays. **Range noise** perturbs their measured distance.
**Actuation lag** delays requested velocities by up to three extra ticks.

For a controller comparison choose one of the two proportional gains,
PID, LQR or MPC. To study yielding, leave the controller fixed and compare
**Stop · baseline** with **Move clear · experimental**. The latter can
move along X when a moving track is projected to cross the stopped cart.
Its projection assumes constant velocity. Contact and timeout remain possible.

To make a change mid-run, pause a local warehouse episode. Each button
under **Pause to edit and advance one tick** changes the scene or command
and advances one tick. **+X**, **−X**, **+Y**, **−Y** and **Hold** replace
the request once. Supervision still checks manual motion and clears pending requests. Controller requests resume through the configured delay.
Use **Add agent**, **Remove agent** or the pallet buttons for scene edits.
Placement can fail when the new object would overlap the cart.

## Try an articulated robot

Choose **Humanoid-v5**, **Ant-v5** or **Swimmer-v5**. Start with **Passive**,
then try **Sine wave** or **First joint pulse**. These open-loop signals
can make the body fall. **Effort** scales the active signal.

When installed, the Humanoid policy selector also offers TQC and PPO.
They use simulator feedback each environment step. Effort scaling is
hidden for trained policies. Compare them in Control at the same seed.
One displayed tick can include multiple environment steps.

### Compare locomotion policies

On **Mac mini**, choose **Ant-v5** or **Swimmer-v5**, seed 301 and
**30%** effort. Select **Policy backend → C++** and **Gait · experimental**,
apply the settings and start. Pause, open **Control**, then step once.
Watch the forward displacement, episode return and contacts. Save the
run and repeat with **Sine wave** at the same effort. A contact can be
a foot touching the floor. It does not necessarily indicate a fall.

**Python** runs the original Gymnasium loop. The local default **C++**
takes the same Gymnasium model and seeded reset, then owns its MuJoCo
state. One binding call per displayed tick covers action generation,
physics, observations, rewards, termination and capsule geometry. Python
loads any verified actor, requests each tick and records the returned
trace. A missing C++ extension raises an error. The backend and gait
selectors require a worker advertising these capabilities.

Ant and Swimmer run up to 450 steps. With the native worker on seeds
301–320 at 30% effort, Ant averaged 12.08 m forward with the experimental
gait and 0.40 m with the sine wave. Swimmer averaged 1.97 m and −0.47 m.
The Ant gait drifted 2.12 m sideways on average. It can fall at 60%
effort, including on seed 609. Compare more than one seed.

For Ant, select **Heading feedback · experimental**. Watch **Lateral · m**
in Control. This is signed displacement along world Y since reset.
The controller uses the observed torso quaternion and angular velocity
to adjust the four hip commands. It never receives the scored X and Y
positions. The gains were selected on seeds 701–724.

On 40 additional seeds (801–840), heading feedback reduced mean absolute
drift from 1.92 m to 0.51 m at 30% effort, while forward travel increased
from 11.69 m to 12.07 m. At 60%, drift increased from 1.55 m to 1.91 m.
Try seed 609 at 60% to see a case where feedback prevented a fall but
ended 5.12 m off the original line.

For Humanoid, choose **TQC** and compare it to **PPO** on the same seed.
The worker takes two environment steps per displayed tick unless an
episode ends earlier. On seeds 301–320, TQC completed 1,000 steps in
all 20 native runs. The early PPO checkpoint fell in all 20. Float32
inference differences can lead to different contacts and trajectories
between backends. Compare completion, displacement and return across
seeds, even if the first frames agree.

### Reduce Humanoid drift

On **Mac mini** select **TQC · Heading ramp** and compare it to
**TQC · Run**. The experimental version gradually rotates the observation
frame over the first 200 policy calls. Both options use the same verified
weights. The simulator and the scoring frame stay fixed. The ramp uses
the action count and current observation, with no access to world X or Y.

On seeds 1501–1650, the native ramp reduced mean absolute lateral travel
from 12.87 m to 2.03 m. Mean forward travel increased from 62.43 m to
63.77 m. Original TQC fell once, on seed 1525. The ramp finished all
150 episodes. Both Python versions finished all 150. This comparison
covers one checkpoint on flat ground. The repeatable sideways bias
makes the correction specific to this policy and task.

Use a fresh file in the parent workspace with the TQC actor installed.

```sh
uv run python robotics-lab/examples/benchmark_bodies.py reports/ramp.json \
  --tasks humanoid --humanoid-policies tqc tqc-ramp --start 1501 --count 150
```

### Test stance and recovery

In **Control**, select **Mac mini**, then **Ant** or **Humanoid**.
Pick a controller and a seed. Choose the surface friction and payload,
then load the episode. Keep that seed when switching policies. Save each
run before resetting. Use the timeline to compare forward and lateral
travel, contact count and cumulative motor command RMS. RMS measures
the size of the commands, not energy consumption.

- **Ant** has a **Stride** option for higher effort. Start at 60%.
  It combines a periodic gait with feedback from yaw, yaw rate, filtered
  lateral velocity and integrated lateral motion. At 80% it can drift
  farther and fall more often on standard ground.
- **Humanoid** offers **TQC · Soft start**, which rotates the observation
  frame gradually over 100 calls and scales the first ten actions by 0.8.
  Use **TQC · Mirror recovery** for the same start with a reflex. Below
  −0.85 m/s of observed lateral velocity it reflects the input and action
  coordinates for the rest of the episode. An initial −0.10 rad heading
  correction decays by 3% per call. The switch can increase drift.
- **TQC · Payload compensation** uses the simulator's observed torso
  mass to correct the inertial and velocity inputs before heading ramp
  inference, then scales and clips the commands. This assumes the stock
  model and access to its mass channel. A physical sensor is not implied.

Friction changes the sliding coefficient on both sides of the contact.
Ballast is a fraction of unloaded mass. By default it sits at the center
of the torso. These settings take effect before reset.

On an updated Mac mini worker, select a nonzero Humanoid **Y impulse**
to reveal **Push step**. Choose 20, 40, 55, 70, 80, 95 or 100. The
default is 40. Older workers with **Y impulse · step 40** use that fixed
timing. The pulse acts along world Y for one environment step. In
**Control**, check **Applied Y** on the frame containing the push to
distinguish a delivered pulse from an early fall. With two steps per
frame, step 40 appears in frame 20 and step 95 in frame 48.

Recovery means staying upright through 1,000 steps. The simulation ends
at the first fall. Ant runs for up to 450 steps. The TQC variants reuse
verified local weights. The C++ and Python implementations can diverge
after contact.

Start in the parent workspace. These commands write to its `reports/`
directory. The Ant runs require no trained actor. Use fresh output paths.
Add `--backend python` to run the reference implementations.

```sh
cd robotics-lab
uv run robolab conditions ../reports/ant60.json
uv run robolab conditions ../reports/ant80.json --ant-effort 0.8
uv run robolab conditions ../reports/load.json \
  --tasks humanoid --humanoid-policies tqc-ramp tqc-soft tqc-ballast
uv run robolab conditions ../reports/recovery.json \
  --start 9001 --count 64 --tasks humanoid --cases stock push-left push-right wide-reset slick \
  --humanoid-policies tqc-soft tqc-mirror
```

The report records every seed, condition, termination, push and return.
The first policy is the paired baseline. Compare saved and lost runs,
then inspect drift and distance deltas on jointly completed pairs.
Time measurements exclude reset, network, rendering and pacing.

In local C++ runs on seeds 8001–8032, Ant at 60% effort with friction 0.4
and 10% ballast averaged 15.14 m absolute lateral displacement with heading
feedback and 0.38 m with stride. Both finished all 32 runs. Humanoid with
10% ballast at friction 1 finished 0/32 with heading ramp and 31/32 with
payload compensation. At friction 0.4 the corresponding counts were 0 and 28.
On seeds 9001–9064 with a −15 N·s push, soft start finished 8/64 and mirror
recovery finished 58/64. On the seven seeds both finished, mirror increased
mean absolute lateral displacement by 2.16 m. Both finished all 64 without
a push and all 64 with a +15 N·s push on the standard surface.

### Compare sprint, tracking and load estimation

In **Control**, choose **Live**, **Mac mini** and **Policy backend → C++**.
These experimental options require an updated local worker. Humanoid also
needs the verified TQC actor. Select the first policy, choose **Load**,
then **Start**. Save the run and repeat with the second policy. Keep the
same seed and conditions within each pair.

- **Ant-v5** · Set seed 13001 and **Effort** to **80%** for both
  **Stride · experimental** and **Sprint · experimental**. Start with
  **Friction** 1.0 and no payload. Repeat at 0.4 with a 10% payload.
  Compare **Forward · m** and **Lateral · m** together. Sprint can give
  up forward travel on slick ground. If available, repeat with
  **Traction · experimental**. Check **Gait** and **Contact ratio** after
  step 64 to see which gait the worker selected from early contact forces.
- **Humanoid-v5** · Set seed 14001, friction 1.0 and no payload. Choose
  **Y impulse** of **−15 N·s** and **Push step** 40. Compare **TQC · Mirror
  recovery** with **TQC · Recovery tracking**. Check **Applied Y** at frame 20.
  Tracking starts steering back at step 221 using integrated and filtered
  lateral velocity. An early fall can end the run before steering begins.
- **Humanoid-v5 with ballast** · Set seed 15001, friction 1.0, **Payload**
  to **15%** and **Y impulse** to **None**. A nonzero load reveals
  **Payload position** on updated workers. Leave it **Centered**. Compare
  **TQC · Payload compensation** with **TQC · Load estimate**. After the
  first action, the estimator compares observed motion with predictions
  from unloaded and 10% reference models using positions and velocities.
  Compare **Estimated payload** with **Payload**. The native run estimated
  14.3% on this seed. Use this experiment for centered torso loads around
  12–15% of unloaded mass. Use **TQC · Run** for an unloaded baseline.
  To inspect off-center ballast, select **TQC · Load position** when
  available. Shift **Payload position** 2 or 5 cm forward or back. Compare
  **Identified load** and **Estimated position** with the configured values.
  This diagnostic leaves the motor commands from **TQC · Load estimate**
  unchanged for the same setup.

#### Read the paired results

These C++ simulations count every start. Finishing means reaching 450 Ant
steps or 1,000 Humanoid steps. Drift is mean absolute final lateral
displacement on the pairs **both** policies finished. The arrows follow
the policy order above.

| Trial | Finishes | Both finished | Drift |
|---|---:|---:|---:|
| Ant at 80% across six surface and load combinations | 352 → 377 of 384 | 346 | 5.34 → 1.14 m |
| Humanoid with randomized ±15 N·s pushes | 154 → 154 of 192 | 153 | 2.16 → 0.25 m |
| Humanoid with 12.5%, 13.75% or 15% ballast at friction 1.0 or 0.4 | 153 → 260 of 288 | 144 | 2.69 → 3.04 m |

At friction 0.4 with 10% ballast, both Ant policies finished all 64 runs.
Sprint reduced drift from 6.05 to 0.29 m, but mean forward travel fell
from 36.50 to 28.01 m. For Humanoid, both policies finished 94 of 96
positive pushes and 60 of 96 negative pushes. Tracking gained one finish
and lost one on different seeds. Without a push, tracking increased drift
on 32 of 95 shared finishes. With 15% ballast at friction 1.0, load
estimation raised completion from 0 to 42 of 48. No pair finished together
in that case, so drift cannot be compared directly.

A separate Python experiment tested which part of the load controller
helped. Across 16 new seeds each at 0%, 10%, 12.5% and 15% payload,
the same controller finished 63 of 64 trials with estimated mass and
63 with exact mass. Fixing its gains for a heavy load gave 53 finishes,
including all 16 at 15%. The estimate helped most at lighter loads.
These trials used exact simulated state and centered ballast.

#### Reproduce the comparisons

Run these commands in the `robotics-lab` checkout with fresh output paths.
The push benchmark samples one step from 20 through 100 per seed and
reuses it for both directions and policies. Studio uses the selected
**Push step** for each run. Use the benchmark for randomized timing
or the intermediate 13.75% load.

```sh
uv run robolab conditions reports/ant18.json \
  --tasks ant --start 13001 --count 64 --ant-effort 0.8 --ant-policies stride sprint \
  --cases stock slick grip grip-loaded heavy combined
uv run robolab conditions reports/track18.json \
  --tasks humanoid --start 14001 --count 96 --humanoid-policies tqc-mirror tqc-track \
  --cases stock push-left push-right --push-window 20 100
uv run robolab conditions reports/load18.json \
  --tasks humanoid --start 15001 --count 48 --humanoid-policies tqc-ballast tqc-load \
  --cases ballast-125 ballast-1375 ballast-150 slick-125 slick-1375 slick-150
```

### Test traction, load position and push timing

Use **Control → Live → Mac mini** with the **C++** backend. Save each
baseline, then change one setting and press **Load**. The experiments
below keep the seed and all other settings fixed. The new methods are
experimental and available on updated workers. Humanoid requires the
verified TQC checkpoint.

#### Can contact forces guide the gait?

Choose **Ant-v5**, seed 24001, **80%** effort, friction **0.4** and
**10%** payload. Compare **Sprint** with **Traction**. Scrub from frame
64 to 65 and watch **Gait**. The controller uses the first 64 steps of
contact forces to select a gait once. The contact ratio is the largest
observed horizontal force magnitude divided by the vertical force
for a qualifying contact. It excludes negligible or saturated vertical
readings. The policy never receives the configured coefficient.

| Peak contact ratio | Action from step 65 |
|---|---|
| Below 0.365 | Set the Sprint frequency to 1.25 Hz |
| From 0.365 up to 0.58, excluding 0.58 | Blend the Stride and Sprint oscillators with Sprint steering |
| At least 0.58 or no usable contact | Keep Sprint |

On 512 starts per method, both finished 511. Mean forward travel rose
from 25.91 to 31.34 m, and final drift above 2 m fell from 53 to 43
runs. At friction 0.5 without a load, mean drift **increased** from
0.45 to 0.85 m. Use the 80% setting to reproduce these results.
Separate 100% effort trials in the benchmark showed worse drift.

#### Can the robot locate the load?

Choose **Humanoid-v5**, seed 24102, friction **1.0**, **15%** payload,
**5 cm forward** and no impulse. Compare **TQC · Load estimate** with
**TQC · Load position** at frame 1. The latter adds a diagnostic.
**Control estimate** is the original centered estimate used by the
motors. **Identified load** and **Estimated position** come from fitting
mass and position together. A positive position is forward. A dash
indicates an unavailable estimate, including position without a load.

The worker replays the first command in independent reference simulations.
It fits the velocity response with three bounded Gauss–Newton iterations.
The inputs are 22 generalized positions, 23 velocities and the previous
command. Only the evaluator sees the configured load and offset.
The same gain and steering remain active in both methods. The 192 pairs
produced matching trajectory summaries and 174 finishes per method.

The model assumes rigid ballast with the torso's distribution of inertia.
Even a small push during the first 15 ms, measurement noise or an
unexpected load shape can spoil the fit. Accuracy with clean simulated
state does not establish accuracy on a physical robot.

#### Does push timing change recovery?

Choose **Humanoid-v5**, **TQC · Recovery tracking**, seed 24202, no load,
friction **1.0** and a **−15 N·s** impulse. Compare **Push step** 40 and
80. Look at **Applied Y** in frames 20 and 40. The same seed finishes
with the earlier push and falls with the later push.

| Push | Finishes at step 40 | Finishes at step 80 |
|---|---:|---:|
| −15 N·s | 53/64 | 24/64 |
| +15 N·s | 63/64 | 60/64 |

These counts include every start. One seed fell before the later push
in both directions. Push delivery and completion are separate metrics.

#### Run the four benchmarks

From the `robotics-lab` checkout, choose fresh report paths. The ice and damp cases denote friction
coefficients 0.3 and 0.5. The combined case uses 0.4 and 10% payload.
Forward and rear positions use 5 cm displacements.

```sh
uv run robolab conditions reports/traction19.json \
  --tasks ant --start 24001 --count 64 --ant-effort 0.8 --ant-policies sprint traction \
  --cases ice ice-loaded slick combined damp damp-loaded stock heavy
uv run robolab conditions reports/load19.json \
  --tasks humanoid --start 24101 --count 32 --humanoid-policies tqc-load tqc-identify \
  --cases rear-100 heavy front-100 rear-150 ballast-150 front-150
uv run robolab conditions reports/early19.json \
  --tasks humanoid --start 24201 --count 64 --humanoid-policies tqc-track \
  --cases push-left push-right --push-window 40 40
uv run robolab conditions reports/late19.json \
  --tasks humanoid --start 24201 --count 64 --humanoid-policies tqc-track \
  --cases push-left push-right --push-window 80 80
```

### Reproduce a body experiment

Start in the parent workspace with the integration environment installed.
The body check and Ant benchmarks work without trained actors. The final
Humanoid benchmark requires both verified local policies. Choose fresh
output files.

```sh
cd robotics-lab
uv run robolab check bodies
cd ..
uv run python robotics-lab/examples/benchmark_bodies.py reports/gaits.json --effort 0.1 0.3 0.6
uv run python robotics-lab/examples/benchmark_bodies.py reports/heading.json \
  --tasks ant --start 801 --count 40 --effort 0.1 0.3 0.6
uv run python robotics-lab/examples/benchmark_bodies.py reports/humanoid.json --tasks humanoid
```

The benchmark alternates backend order, reports each paired outcome and
pools worker timings across moving frames. It excludes initialization,
server pacing, networking and drawing. A 30 Hz miss here means that one
call took longer than 33.33 ms. Ant and Swimmer use their own simulated
step durations, 50 and 40 ms respectively.

Run the open-loop search separately from the parent directory. A smoke
check takes seconds. The full search fits coefficients on seeds 21–26,
evaluates four policies on held-out seeds and writes two CSVs plus
`gaits.json`. It leaves the installed coefficients unchanged.

```sh
uv run robotics-lab/examples/search_gaits.py --check
uv run robotics-lab/examples/search_gaits.py --output reports/search
```

To extend the runner, start with [Body::step](https://github.com/johnhenning/robotics-lab/blob/main/bodies/include/robolab/body.hpp).
[BodyMetrics](https://github.com/johnhenning/robotics-sim/blob/main/include/robotics_sim/body_metrics.hpp)
owns the stock Gymnasium task definitions.
[Actor](https://github.com/johnhenning/control-lab/blob/main/src/control_lab/include/control_lab/actor.hpp)
owns deterministic inference. Keep the Python reference in sync and add
paired cases to `examples/check_bodies.py`. After a header change,
[update the integration lock](./builds.md#change-a-provider) first. Rebuild
the parent environment with `uv sync --reinstall-package robolab-bodies`.
The build requires a C++20 compiler.

## Troubleshoot a live run

| Symptom | What to do |
|---|---|
| Load and Apply are disabled | Check **Live**, connection status and the seed range of 0–999999. Unchanged settings require no load. |
| Warehouse experiments are missing | Select **Mac mini** and **Warehouse**. Pause a nonterminal episode to enable one-tick edits. |
| Testbench is missing or stops responding | Only configured hosts appear. Reset to reconnect or load a local run. A requested trained policy must also be installed on the selected worker. |
| Timing looks worse at 2× | The cart budget drops from about 33.3 ms to 16.7 ms. Compare **Response** and **Budget** in Runtime. Response includes dispatch and worker communication. Tick compute excludes delivery and drawing. Manual steps have no deadline. |

Continue to [recordings and sensor replay](replay.md) or the [handbook home](index.mdx).

## Giving instructions

In **Simulation → Live**, save the shared run before loading another.
Choose **Mac mini**, an environment and a seed. Select **Load** and stay paused.

1. Under **Give an instruction**, choose an example or type an affirmative
   request. **Local rules** checks the steps. When available, **Apple
   on-device** also checks each intent against those rules.
2. Select **Preview plan** to review up to five steps without moving.
   Join steps with “then”. A block transfer takes two steps. Put stop or finish last.
3. Choose **Run plan**. **Pause** lets you inspect or advance one tick.
   **Resume** continues the plan. **Cancel plan** discards remaining
   steps and pauses the simulation. Changes invalidate the preview.

| Environment | Try this | Constraints |
|---|---|---|
| City intersection | Wait for green then go | Select **Fusion**. A green signal requires a traffic light. |
| Highway traffic | Stay in this lane and drive at 15 m/s | With **Fusion**, use speed limits of 1–25 m/s and advances of 1–250 m. Leave room to brake before the route ends. |
| Warehouse | Wait 1 second then go to the north goal | Select **Supervised**. Goals are north, center or south. Advances accept 0.2–10 m and speed limits accept 0.1–1.45 m/s. |
| Tabletop grasping | Put the red block in the left bin | Choose red, green or blue and a left or right bin. |

Waits take 0.1–12 simulated seconds. Advances measure progress along X.
If a plan fails, check the highlighted step’s reason. The default warehouse
controller can stop in the moving actor’s path on a southbound crossing.
For that route, try **Move clear** with **Pass memory**.

### Compare tabletop policies

Select **Tabletop grasping**, choose **Arm policy** and load seed **41**.

- **Color detector + IK** uses an idealized overhead image and inverse
  kinematics. Try “Pick up the green block”, then “Place it in the right
  bin then return home”. Watch the fingers close and check the camera
  after release.
- **Table VLA · experimental** accepts one transfer immediately after
  reset. The local interpreter extracts the color and side. The trained
  vision-language-action policy reads the initial image and joint state
  and predicts 151 sets of joint targets in one pass. It cannot replan
  after a disturbance. Studio checks for lift, release and visibility
  in the requested bin. Reset before the next transfer.

### Run and extend a mission

From the `robotics-lab` checkout, use fresh output paths. The CLI runs
its own simulation. Without `--preview` it executes the accepted plan.

```sh
uv run robolab instruct --mode city --text "Wait for green then go" --preview
uv run robolab instruct --mode grasp --text "Put the red block in the left bin" \
  --seed 41 --output reports/red-left.json
uv run robolab train-table --output data/table-vla.npz
uv run robolab instruct --mode grasp --policy learned --seed 41 \
  --text "Put the blue block in the right bin"
uv run robolab check grasp
uv run robolab check table-vla
uv run robolab check missions
```

Restart Studio after training. For another checkpoint directory, set
`ROBOLAB_POLICY_DIR` and keep the filename `table-vla.npz`. For warehouse
instructions, [configure supervision](builds.md#run-a-supervised-simulation).
To add a step, update the parser
in `reasoning_lab.instructions`, the scene checks and runner in
`examples/missions.py` or `examples/route_mission.py`, and the mission tests.

### Try VLA policies on LIBERO Spatial {#try-smolvla-on-libero-spatial}

Open **Simulation → VLA policies**. The old `/simulation#vla` link still
opens this page under the same mount path. Start with **SmolVLA** on
**Mac mini**. Change **Model** to see the available **Run on** targets.
An unavailable policy has no configured worker.

| Model and CLI ID | Policy inputs in addition to text | Action |
|---|---|---|
| [SmolVLA](https://huggingface.co/lerobot/smolvla_libero) `smolvla` | Overhead and wrist RGB, arm state | Relative motion |
| [π₀.₅](https://huggingface.co/lerobot/pi05_libero_finetuned_v044) `pi05` | Overhead and wrist RGB, arm state | Relative motion |
| [X-VLA](https://huggingface.co/lerobot/xvla-libero) `xvla` | Overhead and wrist RGB, arm pose | Absolute pose |
| [OpenVLA 7B](https://huggingface.co/openvla/openvla-7b-finetuned-libero-spatial) `openvla` | Overhead RGB only | Relative motion |

1. Choose **Scene** and **Seed**. Scenes 0–9 describe the black bowl’s
   starting location, including **Table center** (2), **Top drawer** (4)
   and **On stove** (7). **Use example** restores the scene instruction.
2. Choose **Start run**. The policy receives your text directly without
   plan preview. LIBERO scores the selected scene’s fixed goal even
   when your text requests something else.
3. Inspect **Overhead**, **Wrist** and the seven action channels. Use the
   lab’s **Pause**, **Resume** or **Cancel**. Drag the slider to inspect
   a captured frame and choose **Latest** to follow the run again. The
   [frame units](http.md#libero-jobs) depend on the selected policy.

One shared job runs at a time. The eight-minute budget includes pauses.
Use **Download run · JSON** to save both camera previews, tool state,
actions, timing, task and policy revision after the run. Starting another job replaces the trace.

### Enable the optional worker

Before downloading, check available storage, the selected model cards,
the [LIBERO code license](https://github.com/Lifelong-Robot-Learning/LIBERO/blob/master/LICENSE)
and [scene assets](https://huggingface.co/datasets/lerobot/libero-assets/tree/main).
Review the [Gemma terms](https://ai.google.dev/gemma/terms) for π₀.₅
and the [Llama 2 license](https://www.llama.com/llama2/license/) for OpenVLA.
Prepare only the models you can use. Keep the cache outside source control.

Run setup as the Studio user. Preparation downloads pinned resources
into the local cache. The worker uses a separate Python 3.12 environment
in `vla/.venv` and runs offline. Studio stays on Python 3.14.

```sh
cd vla
uv run prepare.py --models smolvla
cd ..
export ROBOLAB_VLA_WORKER="$PWD/vla"
uv run robolab check vla-jobs
uv run robolab studio --legacy-only
```

To reproduce a run, from the `vla` directory on Apple silicon use the following
commands. Use `--device cpu` for a slower CPU run. Seeded placement uses
the simulator reset function. It differs from published LIBERO evaluations
using saved starting states.

```sh
uv run check_simulator.py
uv run check_policy.py --device mps
uv run rollout.py --device mps --task 0 --seed 41 --output ../reports/bowl.json
uv run benchmark.py --device mps --seed 41
```

The job check uses test subprocesses. Omit `--legacy-only` when running
with the warehouse supervisor.

#### Add a Linux GPU worker

Use an x86-64 Linux host with a CUDA-capable NVIDIA GPU, compatible driver,
EGL, `flock` from util-linux and uv. Copy the matching `vla` sources, `pyproject.toml` and `uv.lock`
to the worker host. The fixed SSH path `~/.robotics-lab/vla/worker`
can be a symlink to a versioned worker directory. As the SSH user,
create the environment there and test the desired policies. For example, to
compare SmolVLA with X-VLA, run the following on Linux.

```sh
cd ~/.robotics-lab/vla/worker
uv sync
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl
uv run prepare.py --models smolvla xvla
uv run check_simulator.py
uv run rollout.py --model xvla --device cuda --task 2 --seed 41
```

To add `pi05` or `openvla`, prepare and test each ID the same way.
On the Studio host, configure an SSH alias for the worker account and
verify that `ssh -T -o BatchMode=yes gpu-worker true` succeeds. Replace
`gpu-worker` with that alias. From the `robotics-lab` root, set these
variables in the Studio service environment and restart it.

```sh
export ROBOLAB_VLA_WORKER="$PWD/vla"
export ROBOLAB_VLA_SSH_HOST=gpu-worker
export ROBOLAB_VLA_TESTBENCH=smolvla,xvla
```

The comma-separated list advertises **Testbench** only for the named
policies. Omit it for local SmolVLA alone. Studio starts the remote
`.venv/bin/python` over SSH with CUDA, EGL and offline inference enabled.
The model ID, scene, seed and text travel through standard input. No
additional web listener is needed. The remote supervisor releases the
GPU when you cancel, disconnect or reach the eight-minute limit. Studio
reserves the worker using `../benchmark.lock`. Run standalone benchmarks
outside Studio jobs or use the same lock to prevent competing for memory.

#### Compare matched runs

In the prepared Linux worker directory, keep the EGL settings above.
Choose a fresh report directory. The following commands use two scenes
and one seed per model. Omit `--tasks` to evaluate all ten scenes.

```sh
mkdir -p ../reports/paired
uv run benchmark.py --device cuda --model smolvla --tasks 2 7 --seeds 41 > ../reports/paired/smolvla.jsonl
uv run benchmark.py --device cuda --model xvla --tasks 2 7 --seeds 41 > ../reports/paired/xvla.jsonl
uv run compare.py ../reports/paired/smolvla.jsonl ../reports/paired/xvla.jsonl
```

Use one complete benchmark log per policy. The comparator checks each
seed and task, prompt, initial observation hash, scene revision, software
versions and device. Its JSON includes the input file hashes, per-episode
outcomes and original model summaries. Compare success and steps first.
`hz` measures simulated steps per wall second. `median_ms` and `p95_ms`
measure policy inference per action chunk. `chunks_late` counts chunks
that took longer than their horizon at 20 Hz. Model loading is timed separately.
The CUDA worker resets the policy’s random stream at the start of every
episode, just like the benchmark. Local SmolVLA rollouts retain the original
Mac and CPU initialization sequence for replay compatibility. A fixed seed
cannot guarantee identical actions across different devices or package versions.

### Mission and worker API

Follow the [Studio HTTP API](http.md) for origin and simulation headers.
Read `GET /api/state` for `instructions`, `engines`, `learned` and `vla`.

| JSON POST | Operation and fields |
|---|---|
| `/api/control` | Preview with `op=plan`, current `generation`, `tick` from `frame.tick`, `engine=local` and `text` up to 240 characters. Check for `error` and review `steps`. |
| `/api/control` | Execute with `op=execute` and the returned `generation`, `tick` and single-use `id`. Follow `frame.mission`. Stop with `op=cancel` and current `generation`. |
| `/api/vla` | Read `op=status` for the model catalog. Use a listed `model` and `host` pair to [start, inspect and export a LIBERO job](http.md#libero-jobs). |

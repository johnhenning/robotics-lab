# Run a simulation in Studio

Open `/robolab` and select **Live**. Check the source above the page title
before touching the controls. Everyone connected to this server shares one
live simulation. **Pause**, **Reset** and configuration changes affect that
session for everyone. All robot commands act in simulation.

For setup, see the [quickstart](quickstart.md). To inspect a run without
changing the shared session, open [Recordings](replay.md).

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

## Troubleshoot a live run

| Symptom | What to do |
|---|---|
| Load and Apply are disabled | Check **Live**, connection status and the seed range of 0–999999. Unchanged settings require no load. |
| Warehouse experiments are missing | Select **Mac mini** and **Warehouse**. Pause a nonterminal episode to enable one-tick edits. |
| Testbench is missing or stops responding | Only configured hosts appear. Reset to reconnect or load a local run. A requested trained policy must also be installed on the selected worker. |
| Timing looks worse at 2× | The cart budget drops from about 33.3 ms to 16.7 ms. Compare **Response** and **Budget** in Runtime. Response includes dispatch and worker communication. Tick compute excludes delivery and drawing. Manual steps have no deadline. |

Continue to [recordings and sensor replay](replay.md) or the [handbook home](index.mdx).

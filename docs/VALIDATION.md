# Cross-repository validation · 2026-12-13

## Implementation and evidence

- robotics-core #2 added optional Rust channels with an in-process Python
  bridge. Unit and cross-thread ordering tests passed. The API copies bytes,
  uses a mutex and supports neither interprocess delivery nor hard deadlines.
- robotics-runtime #3 validates C++ releases, fixed budgets and queue counters.
  The comparison runner uses the earlier dispatcher commit ae25885 remotely.
- perception-lab #2 segments ordered planar returns, compensates ego motion
  and associates tracks. Partial views can produce spurious wall tracks.
- prediction-lab #2 predicts from irregular histories. Adaptive fitting helped
  acceleration and turning in synthetic comparisons. It hurt straight lines
  and sudden stops. Nominal 95% coverage fell to 31% on abrupt stops.
- robotics-belief #1 owns Gaussian state and covariance updates, velocity
  prediction, covariance intersection and pose-to-point propagation.
  Analytical tests and a local Monte Carlo check exercise the math.
- robotics-viz #2 records planar probability ellipses and separate yaw
  intervals and clears missing geometry. The intervals are marginal.
- robotics-lab #3 composes the scenario. The original and changed MuJoCo
  layouts each delivered 60/60 frames. Both recordings passed Rerun
  verification. Raw state sequences matched before and after injecting
  the scene components. See the [replay instructions](../README.md).

## Simulated state uncertainty

Seed 41 produced 8.83 cm ego position RMSE. The first crossing track kept
its ID for 60 frames. Of 45 eligible origins, 40 had enough history to
predict 0.5 s ahead. Mean physical-center error was 17.95 cm. The nominal
disk included all 40 targets on this path. Both layouts share this one
motion and noise realization. Predictions follow visible surfaces and
can shift when the pose changes. No field calibration or closed-loop claim.
The pose source is simulated noisy odometry with intermittent absolute
measurements. The visual SLAM runs below provide no calibrated pose
covariance. Integrating a calibrated pose source remains open.

The Mac mini stores recordings and full states under
`robotics-lab/reports/belief.lTHAUm`. Keep raw runs outside Git.

## Deadline protocol

SLAM lab #58–62 added chained flow anchored to learned depth, asynchronous
key updates, Rust image transfer, provider injection and remote composition.
The default dense path remains available. The first two comparisons are
documented in [GPU progress](https://github.com/johnhenning/slam-lab/blob/main/docs/GPU_PROGRESS.md).
The three-arm matrix uses SLAM 72f04f2, runtime ae25885 and core 371fdb0.
One smoke trial and six measured processes use the same runtime, source,
model, scheduler, image inputs and evaluation. The scorer checks the
local RGB files and timestamps against each remote input manifest.

The camera uses actual TUM fr1/xyz timestamps. Fixed misses count all 798
releases with latency at least 33.333… ms. The separate next-image metric
has 797 deadlines. ATE is RMSE in centimetres after per-trajectory Sim(3)
alignment. The measured interval includes RGB decode, queuing, recovery
and final drain. Pose latency ends at the online output. Loading, synthetic
warm-up, engine construction and report generation are outside replay.

## Benchmarked on Colab

[Re-run or score](../README.md#matched-gpu-replay) using the tools merged
in robotics-lab #4. The six full processes on one NVIDIA L4 used driver
580.82.07, PyTorch 2.14.0+cu130, CUDA 13.0, DA3-Small at resolution 168,
TensorRT MLP, seed 0 and a 16-frame target key interval. The reusable
controller generated the same seven invocations as the experiment,
including the separate smoke test. The table follows execution order.

| Provider | Fixed misses | Next misses | Longest fixed streak | p50 / p95 / p99 ms | FPS | Online / corrected ATE cm | Corrected SE(3) ATE cm |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Direct 1 | 301 | 300 | 37 | 20.6 / 272.6 / 392.4 | 29.13 | 13.49 / 12.14 | 12.50 |
| Flow 1 | 279 | 279 | 32 | 17.9 / 210.9 / 311.2 | 29.31 | 15.79 / 15.57 | 15.99 |
| Flow + Rust 1 | 222 | 224 | 23 | 19.1 / 158.7 / 276.5 | 29.30 | 14.96 / 14.07 | 14.08 |
| Flow + Rust 2 | 217 | 214 | 22 | 18.5 / 174.1 / 326.7 | 29.31 | 14.33 / 14.19 | 14.19 |
| Flow 2 | 290 | 290 | 25 | 18.2 / 232.0 / 363.4 | 29.00 | 15.00 / 14.25 | 14.25 |
| Direct 2 | 308 | 303 | 41 | 20.5 / 252.3 / 411.2 | 29.09 | 13.46 / 12.11 | 12.48 |

Full delivery in each trial, with 796/798 ground truth associations.
Local rescoring checked ATE, translational and rotational RPE against
the raw trajectories with both alignments. In the Rust trials, corrected
Sim(3) translation RPE was 2.93 and 2.81 cm. Both queues peaked at two
frames with 14 full-send retries and zero losses. Even after excluding the
first second, 218 and 213 frames missed their budget. Learned recovery
or pending-key waits coincided with the start of 26/45 and 23/46 late
streaks. The Rust variant includes parallel decode and backpressure.
The comparison measures the combined change. Key choices vary with timing.

Model loading took 3.89–3.95 s, engine setup and verification 4.44–4.49 s,
warm-up 0.48–0.49 s, final drain 0.64–0.93 s. Sampled peaks were
2458–2466 MiB device-wide and 3533–3600 MiB process-tree RSS. Mean CPU
was 261–298% with 100% per core. Device utilization averaged 2.5–3.1%.
Device power averaged 29.5–30.1 W and energy was 1.01–1.04 J/frame.
Whole-device samples can miss short kernels.

**The sustained 30 Hz objective remains open.** The Rust configuration
reduced misses and increased corrected ATE against direct tracking. Do
not promote it to the default. Next test requesting an anchor before
geometric support collapses, retain strict pose validation, profile
contention during recovery and repeat on a held-out route. Evaluate
calibration on independent scenes with occlusion and sudden stops.
No independent reproduction or hardware control validation yet.

### Resume on the Mac mini

The local trial root is `slam-lab/reports/l4-injection1`. Check
`comparison/deadlines.html`, `comparison/scores.txt`, `checked.json`,
`bundle/artifacts`, and the MLflow store. The two exploratory groups
and this matrix produced 17 local finished MLflow runs including smoke
trials. W&B exports are offline. Colab confirmed no active assignments
after retrieval. Reuse ADC while available. Keep data and reports local.

## Changed-map navigation and live simulation

Implemented in [robotics-sim #2](https://github.com/johnhenning/robotics-sim/pull/2)
and [robotics-lab #6](https://github.com/johnhenning/robotics-lab/pull/6).
The interactive player is in [robotics-viz #3](https://github.com/johnhenning/robotics-viz/pull/3).
Run the integration from `robotics-lab` with `uv run robolab studio`. This separate
CPU experiment uses a fixed-heading MuJoCo cart with planar range sensing,
a rectangular prior and noisy odometry. It does not measure camera SLAM.

### Benchmarked

Both hosts ran one offline smoke episode, then four paced scenarios
(original, changed, traffic, crossing) at seed 41 and a second crossing
at seed 7. MuJoCo 3.17.0 and NumPy 1.26.4. Simulation ran at 300 Hz with
30 Hz sensor/control callbacks. The benchmark used the C++ scheduler.
P99 below is the largest per-run release-to-finish p99 across five runs.
The UI uses its own interactive Python clock and excludes browser rendering
from the compute display.

| Host CPU | Contact-free arrivals | Late active ticks | Worst p99 |
| --- | ---: | ---: | ---: |
| Testbench i7-6700K | 5/5 | 1/1854 | 8.817 ms |
| Colab Xeon, two vCPUs | 5/5 | 1/1854 | 10.171 ms |

Minimum clearance was 0.289 m and largest true terminal error was 0.126 m
on each host. These are short, paired trials. Both hosts missed a deadline.
Sustained deadline compliance, realistic scenes and independent reproduction
remain open. The browser can replay all ten paced trials. Its live runner is
on the Mac mini. Local raw traces, machine details, dependency versions and
source pins are under `reports/sim-{bench,colab}-loop14a`. Colab was released.

### Integration tested

Checked real MuJoCo navigation with native Rust transport, recording import,
streaming, pause, stepping, restart, changing scenarios and seeds, and replay
isolation on the Mac. Desktop and phone-width Chromium checks used a private
HTTPS path. Verified a step and reset over the live event stream from a second
host. Physical phone testing and real hardware control were outside this run.

### Next

Retain the original logs. Record measured browser delay separately from compute,
stress simultaneous clients under network interruption and run a longer
changed-map task with occlusion, randomized geometry and more seeds. Compare
to standard map localization in ROS 2 Nav2 and Gazebo before making claims
about general navigation performance.

### Multi-host studio

[robotics-lab #7](https://github.com/johnhenning/robotics-lab/pull/7) connected
the player. [The optional gateway](https://github.com/johnhenning/robotics-lab/pull/8)
mounts applications under one private endpoint. See [interactive experiments](STUDIO.md)
for the expanded setup. The Mac used a local native wheel. The separate SSH
worker reused the testbench loop14a checkout with the new worker and navigation
scripts. Warehouse, Humanoid, Ant and Swimmer initialized and stepped on both
hosts. All three cached preview sequences played in mobile-width Chromium.
Colab remains a source of recordings only. No trained locomotion policy,
closed-loop camera replay or new production latency claim is included.

## Humanoid policy validation

Integrated the two licensed actors described in [the Studio guide](STUDIO.md).
At the time of testing the hosts ran Gymnasium 1.4.0, MuJoCo 3.17.0 and NumPy
1.26.4. These are offline, deterministic-actor evaluations with one CPU
linear algebra thread, no wall-clock pacing, default environment rewards
and reset seeds 0, 7, 33, 41, 42 and 77. Each row summarizes six episodes.
The two hosts share the same seeds. Distance is signed torso X displacement.
Time per action covers the actor only, averaged first per episode and then
over those six means. It excludes physics, network and rendering.

| Host | Controller | Mean steps | Mean return | Mean forward m | Mean actor ms |
| --- | --- | ---: | ---: | ---: | ---: |
| Mac mini | Passive | 40.2 | 199.57 | 0.01 | — |
| Mac mini | HF PPO | 98.3 | 493.66 | 0.47 | 0.0082 |
| Mac mini | TQC | 1000 | 9826.50 | 62.76 | 0.0339 |
| Testbench | Passive | 40.2 | 199.57 | 0.01 | — |
| Testbench | HF PPO | 100.2 | 503.61 | 0.48 | 0.0278 |
| Testbench | TQC | 1000 | 9826.71 | 62.80 | 0.0732 |

TQC reached the time limit in every trial. PPO and passive fell before the
limit in each trial. Confirmed both policies over the interactive worker
protocol, browser playback, and switching back to Warehouse. The testbench
uses the same actor tensors as the Mac. Raw episode frames and manifests
are in reports/humanoid-local-02 and reports/humanoid-bench-01. The earlier
local-01 run stopped on a floating-point exact-sum assertion and was excluded.
This evaluation uses an independent NumPy inference path, different package
versions from upstream and a small seed set. It does not reproduce published
training or establish hardware transfer. Next compare actions with the
original frameworks, run held-out seeds and test perturbations.

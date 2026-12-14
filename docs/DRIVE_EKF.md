# Differential-drive localization and tracking

Run a simulated cart from its own estimate using pure pursuit on a straight
5 m segment and a 2 m radius quarter circle. Compare wheel odometry alone
with the same propagation corrected by two mapped landmarks. No hardware
interface or external data is used.

## Reproduce

Use adjacent checkouts of [control-lab](https://github.com/johnhenning/control-lab/pull/3)
and [robotics-belief](https://github.com/johnhenning/robotics-belief/pull/3).
The measured revisions were 8fc5ccf and 81ed42c respectively. Run from the
robotics-lab root with Python 3.12 and uv. Choose a fresh output directory.

```sh
uv run --locked --with ../control-lab --with ../robotics-belief \
  python examples/drive_ekf.py --check --output reports/drive-41
uv run --locked --with ../control-lab --with ../robotics-belief \
  python examples/drive_ekf.py --seeds $(seq 0 49) > reports/drive-sweep.jsonl
```

Each stdout line summarizes one run. The optional output directory receives
one JSON file per path, seed and estimator. Each frame holds simulation
time in nanoseconds, noisy left and right wheel increments, landmark
readings in map order, estimated pose and covariance, applied twist and
next controller request. Separate reference and score fields let readers
audit each tick. The check compares the motion model to the drive simulator,
checks motion and landmark Jacobians by finite differences and reconstructs
the EKF states and next commands using only recorded sensor inputs, the
known map and the initial prior.

## Experiment

The fixed world frame uses XY metres and counterclockwise yaw in radians.
The initial mean is (0, 0.15, 0.2), with independent standard deviations
(0.03 m, 0.03 m, 0.04 rad). Draw the initial reference from that prior.
Paired runs share initial samples and wheel noise through their common
prefix. A separate random stream supplies the landmark noise. After the
first correction, commands and actual paths can differ between runs.

At 30 Hz simulated time, apply the previous pure pursuit request to a
no-slip differential drive with 0.4 m track and 1.2 m/s wheel limits.
Add independent 1 mm standard deviation noise to each wheel increment.
Propagate covariance through the constant-twist arc using the Jacobian
with respect to average travel and half-angle. The EKF receives independent
range and relative bearing measurements every fifth tick from landmarks
at (−1, 3) and (5, −2) m. Standard deviations are 3 cm and 0.015 rad.
Landmarks have known identity and continuous visibility. No map learning
or data association is required. Both controllers use only estimated pose.
Stop when estimated distance to the goal is at most 4 cm or after 450 ticks.

## Local results

Seeds 0 through 49, 50 trials per row. RMSE is computed on XY pose error
per run, then averaged equally across runs. Gap is the mean true terminal
distance to the path endpoint. NEES uses the three-component pose residual
with wrapped yaw and full covariance, averaged within each trial and then
across trials.

| Path | Estimator | Mean XY RMSE (m) | Mean gap (m) | Mean NEES | True gap ≤4 cm |
|---|---|---:|---:|---:|---:|
| Straight | Odometry | 0.1158 | 0.1875 | 2.962 | 5/50 |
| Straight | Landmark EKF | 0.0141 | 0.0392 | 3.312 | 26/50 |
| Arc | Odometry | 0.0729 | 0.1008 | 2.986 | 8/50 |
| Arc | Landmark EKF | 0.0157 | 0.0405 | 3.080 | 21/50 |

All 200 simulations terminated on estimated arrival. Only 47 of the 100 EKF
runs also met the 4 cm reference tolerance. EKF position RMSE was lower for
all 100 pairs. These are deterministic development fixtures with matching
noise models and correlated time samples. They provide no evidence of
hardware performance, real-time throughput or calibrated field uncertainty.

## Optional confidence-aware stopping

Add `--confidence` to run a third variant alongside the original two.
The landmark EKF continues pure pursuit until estimated goal distance
plus the longest radius of its nominal 95% XY error ellipse fits within
4 cm. For XY covariance P this radius is
`sqrt(-2 * log(0.05) * largest_eigenvalue(P))`. The controller uses only
the estimate, covariance and path. If the estimated gap reaches 1 mm
while uncertainty remains too high, it holds for more observations.
Unresolved runs still end at 450 ticks. The default distance rule is unchanged.

```sh
mkdir -p reports
uv run --locked --with ../control-lab --with ../robotics-belief \
  python examples/drive_ekf.py --check --confidence --seeds $(seq 0 49) $(seq 100 149) \
  > reports/confidence.jsonl
```

Each pair shares the same initial pose and noise streams. Counts below use
true terminal distance for scoring after the controller stops. Each seed
group contains 50 trials per path. All completed on estimated arrival.

| Seeds | Path | Distance rule ≤4 cm | Confidence rule ≤4 cm | Extra mean time (s) |
|---|---|---:|---:|---:|
| 0–49 | Straight | 26/50 | 50/50 | 0.254 |
| 0–49 | Arc | 21/50 | 50/50 | 0.348 |
| 100–149 | Straight | 25/50 | 50/50 | 0.244 |
| 100–149 | Arc | 24/50 | 49/50 | 0.325 |

Across the 200 paired EKF trials, the mean true terminal gap fell from
39.56 mm to 22.48 mm. The additional motion took 0.293 simulated seconds
on average. Arc seed 142 stopped 42.40 mm from the target. A nominal
single-tick ellipse provides no guarantee at a data-dependent stopping
time. These synthetic results assume correctly identified landmarks and
the specified noise model. They do not establish real-world reliability.

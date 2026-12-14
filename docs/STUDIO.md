# Interactive experiments

Select **Live → Run on**, choose a machine and environment, and press **Load**.
The banner shows the machine that actually owns the current simulation.
The Mac hosts the page, controls the pacing, and stores any snapshots. With
Testbench selected, the SSH worker performs the physics and controller steps.
Browser parameters are never used as shell commands. A disconnected worker
ends the episode. Reset to reconnect or load Mac mini. Sending the next step
and waiting for a reply adds network latency. Tick compute measures worker
time only. Each live episode is shared by everyone with control access.

## Environments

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
  These are untrained open-loop signals. Humanoid often falls almost immediately.
  One displayed tick aggregates the nearest whole number of environment steps
  to 1/30 second, at least one. Reward is summed over that tick.
  An environment termination or 450 displayed ticks stops the trial.
  These diagnostics do not establish locomotion or benchmark performance.

## Optional fixed testbench

Install the same sibling projects, native transport wheel, Gymnasium and MuJoCo
into a Python 3.12 environment at `~/.robotics-lab/studio/.venv` on a trusted
SSH host. Copy `worker.py`, `navigation.py` and `worker.sh` from examples next
to it. Test the login and verify its SSH host key before running
`sh run-studio.sh --testbench my-ssh-alias`. Without the flag only local
execution appears. The worker uses stdin and stdout. It has no web listener.
Keep all datasets, credentials, and generated artifacts outside Git.

## Private sensor playback

To render local research previews from trusted TUM RGB-D folders and a EuRoC
archive with mav0 at the root, use the following optional overlay.

```sh
uv run --locked --with numpy==1.26.4 --with pillow --with imageio-ffmpeg==0.6.0 \
 python examples/previews.py reports/previews \
 --tum ../slam-lab/data/tum/rgbd_dataset_freiburg1_{desk,xyz} \
 --euroc data/euroc/V1_01_easy.zip --sequence v1-01-easy
sh run-studio.sh --previews reports/previews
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

# First headless run

Use Python 3.14, Git and uv. Run commands from the **parent directory** containing the repositories. Each code block starts there. The first example needs only `robotics-lab` and consumes no GPU time.

## 1 · Make one decision

If needed, clone the integration repository with an account that can read it.

```sh
git clone https://github.com/johnhenning/robotics-lab.git
```

```sh
cd robotics-lab
uv sync --locked
uv run --locked examples/handbook/decision.py
uv run --locked examples/handbook/decision.py --future-y -2
```

The track is outside the lane now. Its future position crosses the route, so the planner requests a hold at the current estimated position. The second command moves the forecast away from the route and returns `continue`. [Inspect the planner inputs](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/decision.py).

## 2 · Assemble the stack

For the native components install a C++20 compiler and a Rust toolchain with
Cargo. The [build guide](builds.md) covers platform dependencies and the
prebuilt transport option. The public simulations use the locked stack in
`robotics-lab`. Start with one drive on a seeded T-junction.

```sh
cd robotics-lab
uv run robolab --help
uv run robolab check install
uv run robolab drive --modes random --profiles normal --traffic busy --seeds 41 \
  --sensing fusion --output reports/first-drive.json
```

Open `robotics-lab/reports/first-drive.json` from the parent directory.
Check the outcome and minimum gap in `runs[0]`. Compare the one-second
forecast error with the count of matched tracks. See the [traffic guide](studio.md#reproduce-a-traffic-experiment)
for a paired comparison.

Clone sibling repositories only if you plan to develop the individual
components or run their examples. Some of those builds also use CMake.
Skip existing checkouts so you keep local branches.

```sh
for repo in robotics-core robotics-runtime robotics-sim robotics-belief \
    perception-lab prediction-lab motion-planning-lab reasoning-lab control-lab \
    robotics-bench robotics-viz slam-lab
do
  test -d "$repo" || git clone "https://github.com/johnhenning/$repo.git" || break
done
```

The default warehouse and Studio require the private `robotics-safety`
package beside these checkouts. With repository access, run the following once.

```sh
test -d robotics-safety || git clone https://github.com/johnhenning/robotics-safety.git
```

Without access, use `--safety legacy` on warehouse commands and
`uv run robolab studio --legacy-only` for the original workflow. The
[supervised agent](planner.md#run-a-supervised-agent) requires the package.

## 3 · Close the loop

Use a fresh output path. The navigation command runs simulated time as
fast as possible unless you add `--paced`. The example below uses the
public warehouse baseline. Omit `--safety legacy` to use the installed
supervisor.

```sh
cd robotics-lab
uv run robolab navigation reports/first --safety legacy --modes crossing --seeds 503 \
  --obstacle seeded --guidance interactive
uv run --locked examples/handbook/first_action.py reports/first/crossing-503.json
```

[The inspection script](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/first_action.py) accepts another action via `--decision yield`. The reference run reached the goal in 525 samples. The first lane-clearing action occurred at tick 182. Try `--guidance local` in a different output directory to reproduce contact. Read [how to change the planner](planner.md) before comparing variants.

## If a run fails

- **Missing local project** — check the exact sibling names in [the source map](architecture.md). An import from the wrong checkout can change results.
- **Native build error** — [build and test transport and the scheduler](runtime.md) independently before retrying the integration command.
- **File exists** — keep the original recording and choose an unused output path.
- **Different result** — record each Git revision, controller, guidance, obstacle mode, seed and sensor settings. Inspect the first different decision before comparing final scores.

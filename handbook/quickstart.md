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

For the native components install a C++20 compiler, CMake and a Rust toolchain with Cargo. Check each package's build notes if your platform requires additional headers. Skip existing checkouts so you keep local branches.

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
`sh run-studio.sh --legacy-only` for the original workflow. The
[supervised agent](planner.md#run-a-supervised-agent) requires the package.

## 3 · Close the loop

Use fresh output paths. This script builds sibling dependencies in a uv overlay. It runs simulated time as fast as possible unless you add `--paced`.

```sh
cd robotics-lab
sh run-navigation.sh reports/first --modes crossing --seeds 503 \
  --obstacle seeded --guidance interactive
uv run --locked examples/handbook/first_action.py reports/first/crossing-503.json
```

[The inspection script](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/first_action.py) accepts another action via `--decision yield`. The reference run reached the goal in 525 samples. The first lane-clearing action occurred at tick 182. Try `--guidance local` in a different output directory to reproduce contact. Read [how to change the planner](planner.md) before comparing variants.

## If a run fails

- **Missing local project** — check the exact sibling names in [the source map](architecture.md). An import from the wrong checkout can change results.
- **Native build error** — [build and test transport and the scheduler](runtime.md) independently before retrying the integration command.
- **File exists** — keep the original recording and choose an unused output path.
- **Different result** — record each Git revision, controller, guidance, obstacle mode, seed and sensor settings. Inspect the first different decision before comparing final scores.

# Run a simulation and add an adapter

Start in the workspace directory containing `robotics-lab/`, `robotics-sim/` and the other sibling repositories. Use Python 3.14 and uv. The cart integration also builds a Rust transport and a C++20 runtime. The standalone adapter runs in the simulation checkout’s environment.

## Compare four corridor layouts

Run one seed through all four combinations of map change and cross traffic. Use a fresh report directory each time. The output directory is relative to the workspace.

```sh
uv run --project robotics-lab --locked --isolated \
  --with ./robotics-core/native --with ./robotics-runtime --with ./robotics-core \
  --with ./robotics-sim --with ./robotics-belief --with ./perception-lab \
  --with ./prediction-lab --with ./reasoning-lab --with ./control-lab \
  --with ./motion-planning-lab --with-editable ./robotics-safety \
  python robotics-lab/examples/navigation.py robotics-lab/reports/tutorial-navigation \
  --modes original changed traffic crossing --seeds 41 \
  --guidance interactive --pass-memory
```

| Mode | Crate | Crossing actor |
| --- | --- | --- |
| `original` | In prior position | Absent |
| `changed` | In centre lane | Absent |
| `traffic` | In prior position | Present |
| `crossing` | In centre lane | Present |

The baseline uses `--guidance local` without `--pass-memory`. Compare one option at a time. Interactive guidance can move out of a predicted conflict while yielding. Pass memory suppresses repeated detours when a newly visible face shifts the estimated location of an obstacle already passed. Both are experimental. The recorded A* candidate is a comparison path. The local planner and controller determine the cart's motion.

Use `--obstacle seeded` to vary crate placement. Add `--paced` for scheduler measurements. The default runs as fast as possible. Each 30 Hz tick includes ten MuJoCo substeps. Slow callbacks still advance one simulation tick. Compare deadline misses separately from simulated elapsed time.

## Inspect a decision

Read the first yield from the crossing run. The frame records the velocity applied during the preceding interval and the controller request for the next one. Delay and manual overrides can make them differ.

```sh
uv run --no-project --python 3.14 \
  python robotics-lab/examples/handbook/inspect_yield.py robotics-lab/reports/tutorial-navigation/crossing-41.json
```

[Edit inspect_yield.py](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/inspect_yield.py). To inspect a different decision, change the frame filter and the message for an empty result. Add `waypoint` to `keys` to see the planner target.

Check `outcome`, `min_clearance` and `goal_error` together. Arrival uses the estimate. The evaluator measures the actual terminal gap and latches contact. A low localization error alone says little about the route taken.

## Add a headless Gymnasium adapter

The following runnable example wraps a two-joint arm in the studio's `step()` and `close()` lifecycle. The policy receives a copy of the task observation. The adapter validates commands, advances physics and records evaluation fields separately. A zero policy is a deterministic plumbing check.

```sh
uv run --project robotics-sim --locked --isolated \
  python robotics-lab/examples/handbook/reacher.py --seed 41
```

[Edit reacher.py](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/reacher.py). Replace `zero_policy` with a function that maps the observation to two normalized torques in [−1, 1]. Run the same command again. The script compares two three-step trials with the same seed and raises an error on divergence.

These are post-step records. The first record has tick 1. For a viewer that expects tick 0, emit a reset snapshot before applying the first command. Use the environment's timestep for simulation timestamps. Keep host latency on a monotonic wall clock.

## Connect a new task to the studio

1. Put reusable physics and sensor logic in `robotics-sim`. For cart-compatible backends, implement `sense()`, `advance(vx, vy)` and `reference()`. Call `sense()` once per tick. Preserve sensor-frame XY metres, noisy odometry increments and acquisition ticks. Keep the cart, crate, actor and contact truth in `reference()`.
2. Add the integration factory in `robotics-lab/examples/worker.py`. Follow `local(mode, seed, options)` and `Body`. Validate supported task and policy combinations. Each reset must create fresh estimator, controller and simulator state.
3. Extend the allowed modes and recording validation in `robotics-viz/src/robotics_viz/studio.py`. Add a renderer and controls under its `web/` directory. The arm example above lacks geometry and registration, so it runs standalone only.
4. Check deterministic replay, invalid actions, termination, cleanup on early exit and unsupported hosts. Compare recorded actions and timestamps across repeats. Host timings can vary.

For a grasping example see `robotics-sim/src/robotics_sim/fetch.py`. Its optional manipulation environment uses a separate MuJoCo version and runs at 25 Hz. Review the Fetch model terms in `robotics-sim/README.md` before use.

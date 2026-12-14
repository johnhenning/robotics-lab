# Run a simulation and add an adapter

Start in the workspace directory containing `robotics-lab/`, `robotics-sim/` and the other sibling repositories. Use Python 3.12 and uv. The cart integration also builds a Rust transport and a C++20 runtime. The standalone adapter below needs only the simulation checkout.

## Compare four corridor layouts

Run one seed through all four combinations of map change and cross traffic. Use a fresh report directory each time. The launcher changes into `robotics-lab` before resolving the output path.

```sh
sh robotics-lab/run-navigation.sh reports/tutorial-navigation \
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
uv run --no-project --python 3.12 python - <<'PY'
import json
from pathlib import Path

record = json.loads(Path("robotics-lab/reports/tutorial-navigation/crossing-41.json").read_text())
frame = next(f for f in record["frames"] if f["decision"] == "yield")
print(frame["tick"], frame["stamp_ns"], frame["hazard"])
print(frame["applied"], frame["action"], frame["reason"])
print(record["summary"])
PY
```

Check `outcome`, `min_clearance` and `goal_error` together. Arrival uses the estimate. The evaluator measures the actual terminal gap and latches contact. A low localization error alone says little about the route taken.

## Add a headless Gymnasium adapter

The following runnable example wraps a two-joint arm in the studio's `step()` and `close()` lifecycle. The policy receives a copy of the task observation. The adapter validates commands, advances physics and records evaluation fields separately. A zero policy is a deterministic plumbing check.

```sh
uv run --project robotics-sim --locked --isolated python - <<'PY'
from contextlib import closing
import json
import gymnasium as gym
import numpy as np


class Reach:
    def __init__(self, seed, policy):
        self.env = gym.make("Reacher-v5")
        self.policy = policy
        self.tick = 0
        self.done = None
        try:
            self.obs, _ = self.env.reset(seed=seed)
        except Exception:
            self.close()
            raise

    def step(self):
        if self.done:
            raise RuntimeError("Start a new episode")
        action = np.asarray(self.policy(self.obs.copy()), dtype=np.float32)
        if not self.env.action_space.contains(action):
            raise ValueError("Invalid arm action")
        self.obs, reward, ended, limited, _ = self.env.step(action)
        self.tick += 1
        self.done = "terminated" if ended else "timeout" if limited else None
        t = self.tick * self.env.unwrapped.dt
        return dict(tick=self.tick, t=t, stamp_ns=round(t * 1e9),
                    applied=action.tolist(), reward=float(reward), done=self.done)

    def close(self):
        self.env.close()


def sample(seed):
    with closing(Reach(seed, lambda obs: np.zeros(2))) as run:
        return [run.step() for _ in range(3)]


frames = sample(41)
assert frames == sample(41)
print(json.dumps(frames, allow_nan=False))
PY
```

These are post-step records. The first record has tick 1. For a viewer that expects tick 0, emit a reset snapshot before applying the first command. Use the environment's timestep for simulation timestamps. Keep host latency on a monotonic wall clock.

## Connect a new task to the studio

1. Put reusable physics and sensor logic in `robotics-sim`. For cart-compatible backends, implement `sense()`, `advance(vx, vy)` and `reference()`. Call `sense()` once per tick. Preserve sensor-frame XY metres, noisy odometry increments and acquisition ticks. Keep the cart, crate, actor and contact truth in `reference()`.
2. Add the integration factory in `robotics-lab/examples/worker.py`. Follow `local(mode, seed, options)` and `Body`. Validate supported task and policy combinations. Each reset must create fresh estimator, controller and simulator state.
3. Extend the allowed modes and recording validation in `robotics-viz/src/robotics_viz/studio.py`. Add a renderer and controls under its `web/` directory. The arm example above lacks geometry and registration, so it runs standalone only.
4. Check deterministic replay, invalid actions, termination, cleanup on early exit and unsupported hosts. Compare recorded actions and timestamps across repeats. Host timings can vary.

For a grasping example see `robotics-sim/src/robotics_sim/fetch.py`. Its optional manipulation environment uses a separate MuJoCo version and runs at 25 Hz. Review the Fetch model terms in `robotics-sim/README.md` before use.

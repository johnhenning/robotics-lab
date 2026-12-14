# Extend the planner

A cart can clear a pallet, see its far face, then turn back into a detour. Its estimate of the pallet centre moved. The first task is to reproduce that failure without changing the sensor inputs or the controller.

## Compare two policies

From the workspace root, run each variant in a fresh directory. Both use the same seeds, obstacle distribution and interaction rule.

```sh
sh robotics-lab/run-navigation.sh reports/before --safety legacy --modes crossing \
  --seeds 925 932 --obstacle seeded --guidance interactive
sh robotics-lab/run-navigation.sh reports/after --safety legacy --modes crossing \
  --seeds 925 932 --obstacle seeded --guidance interactive --pass-memory
```

```sh
uv run --project robotics-lab --locked robotics-lab/examples/handbook/compare_plans.py robotics-lab/reports/before robotics-lab/reports/after
```

[Inspect the comparison script](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/compare_plans.py) to see how it extracts transitions.

| Seed | Original | With pass memory |
|---|---|---|
| 925 | Timeout after 541 frames | Goal after 523 frames |
| 932 | Timeout after 541 frames | Goal after 517 frames |

The optional policy tracks the exit lane without slowing for the intermediate waypoint once alongside the pallet. At 1.55 m past its estimated centre, it suppresses a renewed detour until the gap drops below 1 m, the travel direction reverses or pose confidence deteriorates. Dynamic yielding and the scan brake still run. The planner remembers one fixed obstacle. Replacing it with an unrelated obstacle requires a new association strategy.

## Inject a planner without changing the simulator

Open [audit_planner.py](https://github.com/johnhenning/robotics-lab/blob/main/examples/audit_planner.py). Its `AuditPlanner` delegates to the original planner, counts each request and returns the unchanged route. The example injects it into an isolated episode before the first observation.

```sh
cd robotics-lab
uv run --with ../robotics-core/native --with ../robotics-core \
  --with ../robotics-sim --with ../robotics-belief --with ../perception-lab \
  --with ../prediction-lab --with ../reasoning-lab --with ../control-lab \
  --with ../motion-planning-lab --with-editable ../robotics-safety examples/audit_planner.py
```

The counts describe planner requests. Compare them with final `frame["decision"]` values to find downstream overrides. To change behavior, return a different `Route` in one well-defined case and retain the base behavior elsewhere. Keep the `box` estimate available to the recorder.

## Test the change

```sh
cd robotics-lab
uv run --locked pytest -q tests/test_navigation.py
```

Test both travel directions, a moving track after a cleared obstacle, delayed action, missed scans and uncertain pose. Compare contacts, timeouts and minimum clearance before looking at speed. A run that reports arrival can still have a large true terminal error. See [state estimation](estimation.md).

## Inject sensor and command faults

From the parent workspace, keep the seeds constant and vary one fault at a time. Then combine them to test interactions.

```sh
sh robotics-lab/run-navigation.sh reports/faults --safety legacy --modes crossing \
  --seeds 41 503 925 932 --obstacle seeded --guidance interactive \
  --pass-memory --noise 0.03 --dropout 0.25 --delay 3
```

Here range noise has a 3 cm standard deviation. Each beam has a 25% loss probability. Three additional command ticks add 100 ms, so the first request appears in `applied` at tick 4. Compare `action` with `applied` before attributing a contact to the current planner request.

With default sensors, pass memory reached four goals on these seeds. With all three faults, seeds 503, 925 and 932 made contact with either planner variant. These targeted regression cases do not estimate safety or general success rates. See [the full stress matrix](https://github.com/johnhenning/robotics-lab/blob/main/docs/STRESS.md).

### Compare scan segmentation

Repeat the fault command above with a new output path and `--calibrated-segmenter`. The experimental variant uses the configured range noise to set the tolerance between adjacent returns. It keeps a 2 cm floor. At 3 cm sensor noise the tolerance rises to about 12.7 cm, which can also merge nearby objects.

On seeds 1200–1215 with the combined faults, interactive guidance, pass memory and the baseline controller, default segmentation reached nine goals with four contacts and three timeouts. The calibrated variant reached all 16 goals. Keep both variants when testing other sensor models.

## Run a supervised agent

From `robotics-lab`, start with the same controller, seed and route strategy.
The first pair differs only in who makes the high-level decision.

```sh
uv run robolab simulate --guidance interactive --controller mpc --seed 41
uv run robolab simulate --guidance interactive --controller mpc --seed 41 --reasoning agent
```

Both use the `robotics-safety` checkout. For historical comparisons,
`--safety legacy` retains the short-range check alone and requires baseline
reasoning. The agent always requires supervision.

Read the experiment IDs from the two summaries. Set `FIRST` and `SECOND`
to those IDs and inspect a stored frame.

```sh
uv run robolab compare "$FIRST" "$SECOND"
uv run robolab replay --experiment "$SECOND" --frame 100
```

Use `configs/agent.yaml` for a seeded warehouse mission with pass memory
and noise-aware segmentation. It also works fully offline after setup.

```sh
uv run robolab run --config configs/agent.yaml
uv run robolab benchmark --package reasoning-lab --methods reactive wait patient agent
```

The benchmark tests recovery on a separate simulated 24-goal workload.
The warehouse uses a single navigation goal. Its local planner chooses
the route and waypoint. Each observation enters a fresh step of the same
`DecisionAgent`. It measures progress, checks localization and scan health,
and inspects the route. A predicted conflict can require a hold. A detour
allows a choice between waiting and taking the alternate waypoint.
Lookahead evaluates expected delay under a synthetic prior over how long
an obstruction persists. An accepted detour stays active while the route,
goal and feedback permit. A hold resets controller integrators and cancels
queued motion. A new observation and the preceding filter result feed
the next decision. The original behavior tree still runs in parallel.

### Try the on-device language model

On a Mac with Swift, the Foundation Models SDK and an available system
language model, run the changed-layout example. Inference can take seconds,
so this mode is restricted to offline simulation.

```sh
uv run robolab run --config configs/apple.yaml
```

Only estimated costs, remaining distance and elapsed waiting ticks enter
the model. It can choose `hold` or `replan` on an open detour.
The agent checks the result. It never gives the model a velocity API,
device connection or shell. A failed availability check stops startup.
A model timeout or invalid response produces a hold and disables further
inference. The normal wait budget still applies. After four calls the agent
uses local lookahead for further choices. Count `Policy selection` entries
in `summary.agent_reasons` to see how often the model actually chose.
Replay preserves the observed response. A new inference may differ.

### Inject a decision policy

See the [agent implementation](https://github.com/johnhenning/reasoning-lab/blob/main/src/reasoning_lab/agent.py)
and [on-device adapter](https://github.com/johnhenning/reasoning-lab/blob/main/src/reasoning_lab/apple.py).
Create one agent per episode. Pass a trusted synchronous callable as
`policy` and set `policy_name`. The callable receives a copy of the evidence
and a tuple of allowed actions. Return one of those exact strings.
Keep a time and call limit inside any external adapter. Raise
`PolicyBudgetExhausted` to resume lookahead. Other exceptions and invalid
outputs request a hold. Test the provider against missing scans, pose loss,
a yield, detours and arrival. Never include a simulator reference in policy inputs.

The final cart gate projects the latest local scan onto the proposed
direction of travel, accounting for the footprint and missing rays.
It can reduce the applied speed after a delay or manual override. A scene
edit invalidates the old scan. A command older than 100 ms, an unusable
scan or insufficient clearance requests zero. A zero target does not
instantly stop the simulated cart or prevent another actor from hitting it.
The assumed braking, sensor and disc geometry apply only to this fixture.

### Repeat the integration matrix

Run the [regression script](https://github.com/johnhenning/robotics-lab/blob/main/examples/check_workflows.py)
from `robotics-lab`. It compares 11 cases across three workflows, including
partial and total sensor loss, with no hardware commands.

```sh
uv run --with ../robotics-core/native --with ../robotics-core --with ../robotics-sim \
  --with ../robotics-belief --with ../perception-lab --with ../prediction-lab \
  --with-editable ../reasoning-lab --with ../control-lab --with ../motion-planning-lab \
  --with-editable ../robotics-safety examples/check_workflows.py
```

Read outcomes, minimum observed clearance and latency together. The script
checks frame consistency, command limits, nominal goals and stationary
behavior under full loss. It reports stress outcomes for analysis.
Use the paced command separately to measure scheduler misses.

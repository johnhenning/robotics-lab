# Extend the planner

A cart can clear a pallet, see its far face, then turn back into a detour. Its estimate of the pallet centre moved. The first task is to reproduce that failure without changing the sensor inputs or the controller.

## Compare two policies

From the workspace root, run each variant in a fresh directory. Both use the same seeds, obstacle distribution and interaction rule.

```sh
sh robotics-lab/run-navigation.sh reports/before --modes crossing \
  --seeds 925 932 --obstacle seeded --guidance interactive
sh robotics-lab/run-navigation.sh reports/after --modes crossing \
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
uv run --locked --with ../robotics-core/native --with ../robotics-core \
  --with ../robotics-sim --with ../robotics-belief --with ../perception-lab \
  --with ../prediction-lab --with ../reasoning-lab --with ../control-lab \
  --with ../motion-planning-lab examples/audit_planner.py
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
sh robotics-lab/run-navigation.sh reports/faults --modes crossing \
  --seeds 41 503 925 932 --obstacle seeded --guidance interactive \
  --pass-memory --noise 0.03 --dropout 0.25 --delay 3
```

Here range noise has a 3 cm standard deviation. Each beam has a 25% loss probability. Three additional command ticks add 100 ms, so the first request appears in `applied` at tick 4. Compare `action` with `applied` before attributing a contact to the current planner request.

With default sensors, pass memory reached four goals on these seeds. With all three faults, seeds 503, 925 and 932 made contact with either planner variant. These targeted regression cases do not estimate safety or general success rates. See [the full stress matrix](https://github.com/johnhenning/robotics-lab/blob/main/docs/STRESS.md).

### Compare scan segmentation

Repeat the fault command above with a new output path and `--calibrated-segmenter`. The experimental variant uses the configured range noise to set the tolerance between adjacent returns. It keeps a 2 cm floor. At 3 cm sensor noise the tolerance rises to about 12.7 cm, which can also merge nearby objects.

On seeds 1200–1215 with the combined faults, interactive guidance, pass memory and the baseline controller, default segmentation reached nine goals with four contacts and three timeouts. The calibrated variant reached all 16 goals. Keep both variants when testing other sensor models.

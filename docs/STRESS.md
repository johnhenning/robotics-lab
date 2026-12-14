# Stress-test simulated navigation

Run from the `robotics-lab` checkout. Choose a fresh output directory each time. This example saves one JSON file per crossing with interactive guidance, seeded crate placement and pass memory enabled. It uses the [supervisor](../handbook/builds.md#run-a-supervised-simulation). Add `--safety legacy` for the public baseline.

```sh
uv run robolab navigation reports/stress-01 --seeds 41 503 925 932 \
  --modes crossing --guidance interactive --obstacle seeded --pass-memory \
  --noise 0.03 --dropout 0.25 --delay 3
```

- `--noise` sets Gaussian range noise standard deviation in metres from 0 to 1. The default is 0.006.
- `--dropout` sets independent beam loss probability from 0 to 1. The default is 0.
- `--delay` adds an integer number of simulated command queue ticks from 0 to 540. The default is 0. At 30 Hz three extra ticks add 100 ms. The action chosen at tick 0 first appears in `applied` at tick 4 in this example.

The saved `config` records all three values. Re-run a parsed record with `trial(record["mode"], record["seed"], **record["config"])`. Wall clock timings may vary.

## Paired results

Run the regression checks and all 56 unpaced simulations from the same checkout.

```sh
uv run --python 3.14 --locked --with ../robotics-core/native --with ../robotics-runtime \
  --with ../robotics-core --with ../robotics-sim --with ../robotics-belief \
  --with ../perception-lab --with ../prediction-lab --with ../reasoning-lab \
  --with ../control-lab --with ../motion-planning-lab python examples/check_stress.py
```

Each row of output gives profile, seed, pass memory flag, outcome, elapsed ticks and minimum clearance in metres. The table counts **goals / contacts / timeouts** for the four seeds above, holding interactive guidance and the baseline controller fixed. Unspecified parameters use defaults.

| Profile | Memory off | Memory on |
| --- | --- | --- |
| Default | 2 / 0 / 2 | 4 / 0 / 0 |
| Noise 0.03 m | 2 / 2 / 0 | 2 / 2 / 0 |
| Loss 25% | 3 / 0 / 1 | 4 / 0 / 0 |
| Delay 3 ticks | 3 / 0 / 1 | 4 / 0 / 0 |
| All three above | 1 / 3 / 0 | 1 / 3 / 0 |
| All three with calibrated segmentation | 3 / 0 / 1 | 4 / 0 / 0 |
| Loss 100% | 0 / 0 / 4 | 0 / 0 / 4 |

Pass memory resolved default timeouts on 925 and 932. With default segmentation both memory settings produced contact under the combined profile on seeds 503, 925 and 932 at ticks 221, 213 and 206 respectively. Treat these hand-picked cases as regression examples. They cannot establish an overall success rate or safety under sensor faults.

## Experimental scan segmentation

Add `--calibrated-segmenter` to the first command with a fresh output path or set `calibrated_segmenter=True` in `trial`. The saved config records the choice. It defaults to false, including when replaying older configs.

The standard deviation of the difference between independent range errors is `sqrt(2) * noise`. This option sets the additive segmentation tolerance to three times that deviation with a 0.02 m floor. With 0.03 m range noise the tolerance becomes 0.1273 m. The segmenter still splits gaps over 0.35 m. A larger tolerance can reduce fragmentation of a noisy surface but may merge nearby objects. This heuristic assumes a known sensor noise setting and uses no ground truth.

For the combined profile, seed 925 still timed out without pass memory. With pass memory it reached the goal on the final tick. A second paired run with pass memory and the same combined faults used seeds 1200 through 1215 inclusive. Default segmentation produced 9 goals, 4 contacts and 3 timeouts. Calibrated segmentation produced 16 goals with minimum clearance 0.331 m across those runs. These are simulation regression cases used during development.

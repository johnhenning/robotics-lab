# Stress-test simulated navigation

Run from the robotics-lab checkout beside its sibling repositories. Choose a fresh output directory each time. This example saves one JSON file per crossing with interactive guidance, seeded crate placement and pass memory enabled.

```sh
sh run-navigation.sh reports/stress-01 --seeds 41 503 925 932 \
  --modes crossing --guidance interactive --obstacle seeded --pass-memory \
  --noise 0.03 --dropout 0.25 --delay 3
```

- `--noise` sets Gaussian range noise standard deviation in metres from 0 to 1. The default is 0.006.
- `--dropout` sets independent beam loss probability from 0 to 1. The default is 0.
- `--delay` adds an integer number of simulated command queue ticks from 0 to 540. The default is 0. At 30 Hz three extra ticks add 100 ms. The action chosen at tick 0 first appears in `applied` at tick 4 in this example.

The saved `config` records all three values. Re-run a parsed record with `trial(record["mode"], record["seed"], **record["config"])`. Wall clock timings may vary.

## Paired results

Run the regression checks and all 48 unpaced simulations from the same checkout.

```sh
uv run --locked --with ../robotics-core/native --with ../robotics-runtime \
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
| Loss 100% | 0 / 0 / 4 | 0 / 0 / 4 |

Pass memory resolved default timeouts on 925 and 932. Both variants made contact under the combined profile on seeds 503, 925 and 932 at ticks 221, 213 and 206 respectively. Treat these hand-picked cases as regression examples. They cannot establish an overall success rate or safety under sensor faults.

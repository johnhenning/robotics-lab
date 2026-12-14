# Experiments and benchmarks

A reproducible comparison needs the inputs, configuration, code revisions, outcome and timing contract. Keep original traces alongside summary metrics. Every shell example starts in the parent robotics workspace with sibling checkouts. Use Python 3.14 and uv. The warehouse example also needs the [native runtime and transport](runtime.md).

## Verify a dataset

The registry in `robotics-bench/manifests/tum.csv` describes two TUM RGB-D archives. List it without downloading data. If you already have the XYZ archive, verify its byte count and SHA-256 in place.

```sh
uv run --project robotics-bench --locked python -m robotics_bench.datasets \
  robotics-bench/manifests/tum.csv
uv run --project robotics-bench --locked python -m robotics_bench.datasets \
  robotics-bench/manifests/tum.csv tum_rgbd/freiburg1/freiburg1_xyz \
  --verify slam-lab/data/tum/freiburg1_xyz.tgz
```

The key order is `dataset/release_id/sequence_id`. New CSV files must use this exact header order.

```csv
dataset,sequence_id,release_id,relative_path,size_bytes,sha256,source_url
```

Use a trusted manifest. The XYZ entry expects 448,204,271 bytes, excluding extraction, working copies and any derived products. Review access rights, use and redistribution terms, free space and source provenance before acquisition. See `robotics-bench/DATASETS.md` for the current project inventory.

| Action after the key | Behavior |
|---|---|
| `--verify FILE` | Hash an existing regular archive in place. |
| `--cache FILE` | Import a verified copy on cache miss. |
| No action | Verify the digest-addressed cache entry. Fail on a miss. |
| `--fetch --license-reviewed` | On a miss, request one public HTTPS archive after operator review. |

Specify `--root robotics-bench/data/sha256` for the same cache across working directories. The default is `data/sha256` relative to the shell. Cache publication uses a temporary file and hard link on the same filesystem. The relative path in the manifest does not select the destination. The downloader rejects redirects and URLs with query strings. Use the provider's authorized workflow for gated archives and verify locally. The review flag records intent for one invocation. Archive verification does not establish licensing or extract data.

## Compare two navigation runs

Choose fresh output directories. The CLI resolves paths from the directory
where you run it. Enter `robotics-lab` to write both logs under its
`reports/` directory, then return to the workspace to compare them. Keep
the seed, scenario, obstacle placement and controller fixed while varying guidance.

```sh
cd robotics-lab
uv run robolab navigation reports/local --safety legacy --modes crossing \
  --seeds 503 --obstacle seeded
uv run robolab navigation reports/interactive --safety legacy --modes crossing \
  --seeds 503 --obstacle seeded --guidance interactive
cd ..
uv run --project robotics-bench --locked python -m robotics_bench.tracking \
  robotics-bench/reports/paired \
  robotics-lab/reports/local/crossing-503.json \
  robotics-lab/reports/interactive/crossing-503.json
```

On the development fixture, local guidance contacted the obstacle at 223 samples. Interactive guidance reached estimated arrival at 525 samples with a true terminal gap of 0.116 m. Seed 503 is a regression case used during development. Repeat on additional seeds, include contacts and timeouts, and retain both the estimated outcome and reference errors.

The tracking CLI accepts distinct, complete `examples/navigation.py` JSON logs. It checks frame numbering, outcome consistency and metric fields, then writes `comparison.json` with input digests and selected scalars. It trusts the supplied summary values. Preserve the full `config` in each source log because the comparison omits settings such as guidance and spin. Studio snapshots and differential-drive logs have different schemas.

By default the comparison requires no tracking SDK. Add `--extra wandb` or `--extra mlflow` to the uv command before `python` and the matching `--wandb` or `--mlflow` flag after the trial paths. W&B writes offline runs and MLflow writes a local SQLite store. Keep backend artifacts private. A failed export can leave a partial directory. Retry in a fresh one.

## Measure deadlines

Unpaced trials advance simulation as fast as callbacks allow. For steady-clock release measurements, repeat the same navigation command with a new destination and `--paced`. A separate `--spin-ns 500000` variant enables bounded final waiting. Record CPU time alongside latency. The browser clock follows different pacing rules.

The warehouse lane reserves 541 releases at 33,333,333 ns, idling after termination. Its report scores active frames only. Inspect `summary.lane`, `timings`, and per-frame `stages`. Compare release-to-finish latency, callback budget overruns, completion rate, transport drops and position RMSE. A fast median can coexist with long stalls. Named stages may exclude bookkeeping and evaluation.

## Score replay without mixing clocks

Use `robotics_bench.timing.read_slam` on a SLAM `release.csv` containing `release_s`, `callback_start_s` and `online_ready_s`. All three columns use seconds on one host timeline. Rows require strictly increasing releases and serial callbacks. The [deadline example](https://github.com/johnhenning/robotics-lab/blob/main/examples/handbook/deadlines.py) demonstrates an exact-boundary miss and an unbounded final callback. It prints the p99 release-to-ready latency in milliseconds and the longest streak of misses.

```sh
uv run --project robotics-bench --locked robotics-lab/examples/handbook/deadlines.py
```

| Scorer | Deadline rule | Last sample |
|---|---|---|
| `robotics_runtime.run` | Finish at or after each job deadline misses. | Scored for periodic tasks. |
| `robotics_runtime.replay` and `robotics_bench.timing.summarize` | Ready at or after the next release misses. | Included in latency, omitted from deadline count. |
| `robotics_bench.deadlines` | Age above a fixed millisecond budget or a missing estimate is late. Equality passes. | Every supplied estimate counts. |

The fixed 30 Hz SLAM comparison separately requires an online pose strictly before 1/30 second from each release, including the final frame. Keep this metric separate from next-frame scores. Never subtract simulator timestamps from host times.

## Preserve evidence

- Record sibling Git revisions and local changes, lockfiles, native build versions, host, thread counts and warm-up procedure. A locked base project alone cannot pin editable sibling checkouts.
- Keep the dataset key, archive digest, selected timestamps, sensor units, coordinate frame, random seeds and per-run settings. Keep reference poses out of estimator and controller inputs.
- Use fresh paths under ignored `reports/` directories. Store large archives and caches under ignored `data/` directories. Exclude credentials, model weights and raw recordings from Git.
- Compare untimed frame fields between repeated runs. Report timing variation separately. Distinguish local tests, integration trials, benchmark measurements and independent reproduction.

## Diagnose a missed deadline

Run a paced trial, then print its three smallest deadline margins. This requires a full headless navigation log. Studio recordings omit the native event stream.

```sh
cd robotics-lab
uv run robolab navigation reports/deadlines --safety legacy --paced \
  --modes crossing --seeds 503 --obstacle seeded --guidance interactive
cd ..
uv run --project robotics-bench --locked python -m robotics_bench.trace_tail \
  --top 3 robotics-lab/reports/deadlines/crossing-503.json
```

Start with `slack_ms`. A nonpositive value means the callback finished at or beyond its deadline. Response time equals dispatch delay plus callback duration. The named stages partition part of that callback. The remainder appears under `unaccounted_ms`. A long interval can include preemption. Use the reported largest component as a profiling lead, then repeat the run before inferring a cause. Omit `--top` to list every miss and callback overrun.

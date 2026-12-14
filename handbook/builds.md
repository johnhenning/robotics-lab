# Build and extend the stack

A fresh checkout of robotics-lab can run the public simulation examples.
Install uv, Git, a C++20 compiler and the platform SDK. Use Python 3.14.
Beliefs, navigation and Studio also need a Rust toolchain with Cargo
(Rust 1.90 or newer), or a compatible robotics-transport wheel.

## Run the public examples

Run these commands in robotics-lab. The scripts select a dependency group
from [the stack project](https://github.com/johnhenning/robotics-lab/tree/main/stack).
Use new output paths for each run.

```sh
sh run-corridor.sh
sh run-scheduled.sh edf
sh run-beliefs.sh
sh run-navigation.sh reports/public-run --safety legacy --modes crossing --seeds 41
sh run-studio.sh --legacy-only
```

The last two commands deliberately select the public simulation baseline.
Supervised and agent controls require the separately distributed supervisor.
The public dependency lock contains no private source. The examples never
require physical hardware. Use the [Studio guide](./studio.md) for the timeline
and body controls. Pretrained actors, SLAM datasets and GPU models are separate.

| Task | Packages added to the base environment |
| --- | --- |
| Corridor | Planning, reasoning, control, visualization and benchmarking |
| Scheduled | Corridor packages and the native scheduler |
| Beliefs | State estimation, visualization and Rust transport |
| Navigation | Planning, reasoning, control, belief, transport, scheduler and C++ warehouse |
| Studio | Navigation packages, benchmarking, visualization and the C++ body runner |

The base contains the integration package, method registry, core,
simulation, perception and prediction. For an experiment using the same
dependencies as Studio, run a tracked script with the Studio group.

```sh
uv run --project stack --group studio python examples/benchmark_conditions.py reports/ant.json
```

Each group shares the stack environment by default. Use a separate
`UV_PROJECT_ENVIRONMENT` directory per concurrent experiment if groups differ.
For a prebuilt transport, set `ROBOTICS_TRANSPORT` to the wheel path before
using a launcher. The override bypasses local Rust compilation. Record that
wheel's digest with your results.

## Run a supervised simulation

Set `ROBOLAB_SAFETY` to the supervisor checkout. The launchers also recognize
an existing adjacent checkout. They load the Python package and pass the
header directory and a content digest to the isolated warehouse build.
Changing the header invalidates the cached extension. An empty
`ROBOLAB_SAFETY` disables discovery. The software does not silently change a
supervised request into a legacy run.

```sh
export ROBOLAB_SAFETY=/path/to/robotics-safety
sh native/check.sh
sh run-navigation.sh reports/supervised --modes crossing --seeds 41
sh run-studio.sh
```

A private uv project can also list `robotics-safety` as a regular dependency
with a non-editable source and set the following build requirement. Use a
wheel install so the public header appears in the installed file manifest.

```toml
[tool.uv.extra-build-dependencies]
robolab-warehouse = ["robotics-safety"]
```

## Change a provider

1. Update the standalone package and run its tests. For a header-only API,
   include `include/<module>/*.hpp` in the wheel and source archive. Use the
   distribution name with hyphens replaced by underscores for the module.
2. Add a Python dependency to the smallest suitable group in
   `stack/pyproject.toml`. Put any Git source in its source table. Keep
   Rust and Python core sources at the same revision.
3. Refresh the lock for the affected package. Generate build requirements
   from the lock and public C++ includes. Review both diffs. The PEP 517
   requirements pin the header providers so each native source archive also
   builds on its own. The compiler discovers installed headers through
   distribution metadata.
4. Run the native tests and repeat the relevant simulation. Compare paired
   outcomes and latency before changing the default.

For example, after publishing changes to the control package, run

```sh
uv lock --project stack --upgrade-package control-lab
uv run python stack/lock_headers.py
uv run python stack/lock_headers.py --check
uv build native
uv build bodies
sh native/check.sh
```

For a Rust change, update both components together. Cargo resolves the
crate graph from the transport package's Cargo.lock. Maturin builds the
PyO3 binding. The integration lock selects the repository revision.

```sh
uv lock --project stack --upgrade-package robotics-core --upgrade-package robotics-transport
sh run-beliefs.sh
```

The local wheel cache tracks Rust sources, both Cargo manifests and
the Python build configuration. A pinned Git source changes only when
its lock entry changes. Use a separate local project for editable development.

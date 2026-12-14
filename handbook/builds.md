# Build and extend the stack

A fresh checkout of robotics-lab can run the public simulation examples.
Install uv, Git, a C++20 compiler and the platform SDK. Use Python 3.14.
Beliefs, navigation and Studio also need a Rust toolchain with Cargo
(Rust 1.90 or newer), or a compatible robotics-transport wheel.

## Run the public examples

Start in the `robotics-lab` checkout. Run `uv run robolab --help` for the
command list or `uv run robolab drive --help` for a command's options.
The CLI selects the dependency group from
[the stack project](https://github.com/johnhenning/robotics-lab/tree/main/stack)
and calls uv directly. Local runs require no shell script. Existing
launch scripts forward to the CLI for compatibility.

Paths supplied to a command are relative to your current working directory.
Use fresh output paths for each run. The last command starts a local
server and keeps the terminal busy until you stop it.

```sh
uv run robolab check install
uv run robolab corridor
uv run robolab scheduled edf
uv run robolab beliefs
uv run robolab navigation reports/public-run --safety legacy --modes crossing --seeds 41
uv run robolab studio --legacy-only
```

The first command checks the native body, transport and warehouse imports.
The scheduled example accepts `edf` (the default) or `fixed`.
The last two commands select the public simulation baseline.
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
simulation, perception and prediction. The driving and locomotion benchmarks
use Studio's dependencies and run independently of the live server.

```sh
uv run robolab drive --modes random --profiles normal --traffic busy --seeds 41 \
  --sensing fusion --output reports/random-41.json
uv run robolab conditions reports/ant.json --tasks ant --cases stock --count 2
```

Groups share the stack environment by default. Set `ROBOLAB_STACK_ENV` to a
different directory for each concurrent run if the groups differ. This
selects the inner stack environment and leaves the CLI environment alone.

To skip local Rust compilation, set `ROBOTICS_TRANSPORT` to a compatible
wheel path. The beliefs command also accepts that path directly, for example
`uv run robolab beliefs ../robotics-core/dist/robotics_transport-*.whl`
when exactly one wheel matches. Record its digest with the results.

## Check an integration

Choose the checks for the components you changed. These commands run locally.
The last three exercise the private supervisor described below.

| Command | What it exercises |
| --- | --- |
| `uv run robolab check install` | Native imports before Gymnasium loads MuJoCo |
| `uv run robolab check native` | Standalone C++ tests |
| `uv run robolab check driving` | Driving, sensor modes and recording round trips |
| `uv run robolab check bodies` | Body control and paired simulation checks |
| `uv run robolab check studio` | Studio controls, replay and supervised decisions |
| `uv run robolab check warehouse` | Warehouse method selection and saved settings |
| `uv run robolab check parity` | Native and Python warehouse traces on the same cases |

## Run a supervised simulation

Set `ROBOLAB_SAFETY` to the supervisor checkout. The CLI also recognizes
an existing adjacent checkout. It loads the Python package and passes the
header directory and a content digest to the isolated warehouse build.
Changing the header invalidates the cached extension. An empty
`ROBOLAB_SAFETY` disables discovery. The software does not silently change a
supervised request into a legacy run.

```sh
export ROBOLAB_SAFETY=/path/to/robotics-safety
uv run robolab check native
uv run robolab navigation reports/supervised --modes crossing --seeds 41
uv run robolab studio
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
uv run robolab check native
```

For a Rust change, update both components together. Cargo resolves the
crate graph from the transport package's Cargo.lock. Maturin builds the
PyO3 binding. The integration lock selects the repository revision.

```sh
uv lock --project stack --upgrade-package robotics-core --upgrade-package robotics-transport
uv run robolab beliefs
```

The local wheel cache tracks Rust sources, both Cargo manifests and
the Python build configuration. A pinned Git source changes only when
its lock entry changes. Use a separate local project for editable development.

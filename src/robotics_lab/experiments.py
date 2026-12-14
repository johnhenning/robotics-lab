"""Named local experiments. Resolve the locked environment separately from user paths."""

import argparse
from pathlib import Path
from tempfile import mkdtemp

from . import stack

_ROOT = Path(__file__).resolve().parents[2]
# Each worker owns its parser, including its --help output and validation.
# Only these checked-in entry points may receive command-line arguments.
WORKERS = {
    "instruct": ("studio", "instruct", "Plan or run a simulated driving, cart or grasping task"),
    "train-table": ("studio", "grasp_vla", "Train the compact tabletop policy from demonstrations"),
    "drive": ("studio", "benchmark_driving", "Benchmark self-driving scenarios and sensing modes"),
    "studio": ("studio", "studio", "Start local Studio or import recordings"),
    "conditions": ("studio", "benchmark_conditions", "Benchmark surfaces, payloads and pushes"),
    "navigation": ("navigation", "navigation", "Write navigation trials to a new directory"),
}
CHECKS = {
    "missions": "examples/check_missions.py",
    "grasp": "examples/check_grasp.py",
    "table-vla": "examples/check_grasp_vla.py",
    "vla-jobs": "examples/check_vla_jobs.py",
    "native": "native/check.py",
    "install": "stack/check_install.py",
    "driving": "examples/check_driving.py",
    "bodies": "examples/check_bodies.py",
    "studio": "examples/check_studio.py",
    "warehouse": "examples/check_warehouse_methods.py",
    "parity": "examples/check_native.py",
}


def register(commands: argparse._SubParsersAction) -> None:
    for name, (_, _, help_text) in WORKERS.items():
        commands.add_parser(name, add_help=False, help=help_text)
    check = commands.add_parser(
        "check", help="Validate the installation, native code or a scenario"
    )
    check.add_argument("suite", choices=CHECKS)
    commands.add_parser("corridor", help="Record and verify the corridor demonstration")
    scheduled = commands.add_parser("scheduled", help="Record and verify scheduler traces")
    scheduled.add_argument("policy", nargs="?", choices=("edf", "fixed"), default="edf")
    beliefs = commands.add_parser("beliefs", help="Record and verify the belief demonstrations")
    beliefs.add_argument("wheel", nargs="?", type=Path, help="Optional prebuilt transport wheel")


def _record(args: argparse.Namespace) -> None:
    group = args.command
    reports = Path.cwd() / "reports"
    reports.mkdir(exist_ok=True)
    argv = ["python", str(_ROOT / "examples" / f"{group}.py")]
    env = {}
    if group == "corridor":
        output = reports / "corridor.rrd"
    elif group == "scheduled":
        output = Path(mkdtemp(prefix=f"{args.policy}.", dir=reports)) / "traces"
        argv.extend([str(output), "--policy", args.policy])
    else:
        output = Path(mkdtemp(prefix="belief.", dir=reports))
        argv.append(str(output))
        env["RERUN_STRICT"] = "1"
        if args.wheel:
            env["ROBOTICS_TRANSPORT"] = str(args.wheel.resolve())
    print(output, flush=True)
    stack.run(group, argv, root=_ROOT, cwd=Path.cwd(), env=env)
    files = [output] if output.is_file() else sorted(output.glob("*.rrd"))
    if not files:
        raise RuntimeError(f"No recordings produced at {output}")
    stack.run(
        group, ["rerun", "rrd", "verify", *map(str, files)], root=_ROOT, cwd=Path.cwd(), env=env
    )


def launch(args: argparse.Namespace, extra: list[str]) -> bool:
    """Return false for ordinary CLI commands handled in the current environment."""
    name = args.command
    if name not in WORKERS and name not in ("corridor", "beliefs", "scheduled", "check"):
        return False
    if not (_ROOT / "stack/uv.lock").is_file():
        raise RuntimeError("Run this command with uv run robolab from a robotics-lab checkout")
    if name in WORKERS:
        group, worker, _ = WORKERS[name]
        script = _ROOT / "examples" / f"{worker}.py"
        stack.run(
            group,
            ["python", str(script), *extra],
            root=_ROOT,
            cwd=Path.cwd(),
            env={"ROBOLAB_CLI_PROG": f"robolab {name}"},
        )
    elif name == "check":
        group = "headers" if args.suite == "native" else "studio"
        stack.run(group, ["python", CHECKS[args.suite]], root=_ROOT)
    else:
        _record(args)
    return True

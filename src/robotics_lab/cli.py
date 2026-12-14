"""Local experiment commands for RoboLab and its installed providers."""

import argparse
import json
import subprocess
import uuid
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import yaml

from . import artifacts, catalog, experiments, warehouse

type Record = dict[str, Any]


def _config(path: Path | None) -> Record:
    if path is None:
        return {}
    text = path.read_text(encoding="utf-8")
    data = yaml.safe_load(text) if path.suffix.lower() in (".yaml", ".yml") else json.loads(text)
    if not isinstance(data, dict) or not all(isinstance(k, str) for k in data):
        raise ValueError("Expected a configuration object with string keys")
    json.dumps(data, allow_nan=False)
    return data


def _run(args: argparse.Namespace) -> Record:
    config = {} if args.command == "simulate" else _config(args.config)
    if args.command == "benchmark":
        return catalog.trial(args.package, args.methods, args.seed, config, args.repeats)
    if args.command == "simulate":
        config = {
            **{k: vars(args)[k] for k in warehouse.WAREHOUSE_METHODS if k in vars(args)},
            "scenario": args.scenario,
            "seed": args.seed,
            "controller": args.controller,
            "safety": args.safety,
            "reasoning": args.reasoning,
            "guidance": args.guidance,
            "noise": args.noise,
            "dropout": args.dropout,
            "delay": args.delay,
            "paced": args.paced,
        }
    if "package" in config:
        if config.keys() - {"package", "method", "methods", "seed", "options", "repeats"}:
            raise ValueError("Unknown subsystem settings")
        if "method" in config and "methods" in config:
            raise ValueError("Choose method or methods")
        names = [config["method"]] if "method" in config else config.get("methods", [])
        if not isinstance(names, list) or not all(
            isinstance(n, str) and n and not n.startswith("-") for n in names
        ):
            raise ValueError("Expected a list of method names")
        seed = config.get("seed", 41)
        repeats = config.get("repeats", 1)
        options = config.get("options", {})
        if type(seed) is not int or type(repeats) is not int or not isinstance(options, dict):
            raise ValueError("Expected integer seed and repeats and object options")
        return catalog.trial(config["package"], names, seed, options, repeats)
    if "scenario" in config:
        if "mode" in config:
            raise ValueError("Choose mode or scenario")
        scenario = config.pop("scenario")
        config["mode"] = "crossing" if scenario == "warehouse" else scenario
    log = warehouse.simulate(config)
    experiment_id = uuid.uuid4().hex
    for frame in log["frames"]:
        frame["run_id"] = experiment_id
    log["run_config"] = {k: v for k, v in log["config"].items() if k != "spin_ns"} | {
        "mode": log["mode"],
        "seed": log["seed"],
    }
    return dict(
        log, schema="robolab.navigation.v1", package="robotics-lab", experiment_id=experiment_id
    )


def main(argv: Sequence[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        prog="robolab", description="Run local robotics experiments and inspect saved results"
    )
    parser.add_argument(
        "--store", type=Path, default=Path("reports/experiments"), help="Experiment directory"
    )
    commands = parser.add_subparsers(dest="command", required=True)
    experiments.register(commands)
    commands.add_parser("methods", help="List installed and adjacent method providers")
    sim = commands.add_parser("simulate", help="Run a full headless warehouse simulation")
    sim.add_argument(
        "--scenario",
        choices=["warehouse", "original", "changed", "traffic", "crossing"],
        default="warehouse",
    )
    sim.add_argument(
        "--controller", choices=["baseline", "gentle", "pid", "lqr", "mpc"], default="baseline"
    )
    warehouse.add_method_arguments(sim)
    sim.add_argument("--safety", choices=("legacy", "supervised"), default="supervised")
    sim.add_argument("--reasoning", choices=("baseline", "agent", "apple"), default="baseline")
    sim.add_argument("--guidance", choices=["local", "interactive"], default="local")
    sim.add_argument("--noise", type=float, default=0.006)
    sim.add_argument("--dropout", type=float, default=0.0)
    sim.add_argument("--delay", type=int, default=0)
    sim.add_argument("--seed", type=int, default=41)
    sim.add_argument("--paced", action="store_true")
    run = commands.add_parser("run", help="Run a JSON or YAML experiment")
    run.add_argument("--config", type=Path, required=True)
    bench = commands.add_parser("benchmark", help="Run paired methods from one package")
    bench.add_argument("--package", choices=catalog.PACKAGES, required=True)
    bench.add_argument("--methods", nargs="+", default=[])
    bench.add_argument("--config", type=Path, help="Method options only")
    bench.add_argument("--seed", type=int, default=41)
    bench.add_argument("--repeats", type=int, default=3)
    replay = commands.add_parser(
        "replay", help="Read the recorded run or an exact frame, without re-running inference"
    )
    replay.add_argument("--experiment", required=True, help="Experiment ID or path to JSON")
    replay.add_argument("--frame", type=int)
    compare = commands.add_parser("compare", help="Compare saved results from one package")
    compare.add_argument("experiments", nargs="+", help="Experiment IDs or JSON paths")
    args, extra = parser.parse_known_args(argv)
    if extra and args.command not in experiments.WORKERS:
        parser.error("unrecognized arguments: " + " ".join(extra))
    try:
        if experiments.launch(args, extra):
            return
        if args.command == "methods":
            result = catalog.describe()
        elif args.command == "compare":
            result = artifacts.compare(
                [artifacts.read(item, args.store) for item in args.experiments]
            )
        elif args.command == "replay":
            result = artifacts.replay(artifacts.read(args.experiment, args.store), args.frame)
        else:
            result = artifacts.save(_run(args), args.store)
        print(json.dumps(result, indent=2, allow_nan=False))
    except subprocess.CalledProcessError as error:
        # Child argparse and uv have already reported the specific failure.
        raise SystemExit(error.returncode) from error
    except (
        ValueError,
        KeyError,
        TypeError,
        RuntimeError,
        OSError,
        OverflowError,
        yaml.YAMLError,
    ) as error:
        parser.error(str(error))

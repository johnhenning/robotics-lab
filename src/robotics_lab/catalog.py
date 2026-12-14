"""Allowlisted in-process providers for Studio, with isolated checkout fallback for CLI."""

import json
import os
import subprocess
import tomllib
from importlib import import_module
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from robolab_methods import Method, execute, registry

PACKAGES = (
    "control-lab",
    "motion-planning-lab",
    "perception-lab",
    "prediction-lab",
    "reasoning-lab",
    "robotics-belief",
    "robotics-bench",
    "robotics-core",
    "robotics-runtime",
    "robotics-safety",
    "robotics-sim",
    "robotics-viz",
    "slam-baselines",
)
type Record = dict[str, Any]


def installed(only: str | None = None) -> dict[str, list[Method]]:
    """Expose only installed built-ins. Never accept import names from a browser."""
    result = {}
    for package in PACKAGES:
        if only is not None and only != package:
            continue
        module = (
            "slam_lab.methods.baselines"
            if package == "slam-baselines"
            else package.replace("-", "_") + ".methods"
        )
        if find_spec(module.partition(".")[0]) is None:
            continue
        try:
            provider = import_module(module)
        except ImportError as exc:
            if only is None or (
                exc.name and (exc.name == module or module.startswith(exc.name + "."))
            ):
                continue
            raise
        result[package] = list(registry(provider.methods()).values())
    return result


def _project(package: str) -> Path | None:
    if package not in PACKAGES:
        raise ValueError("Unknown package")
    root = Path(__file__).resolve().parents[2]
    if not (root / "pyproject.toml").is_file() or not (root / "run-navigation.sh").is_file():
        return None
    repo = root.parent / ("slam-lab" if package == "slam-baselines" else package)
    if package == "slam-baselines" and os.environ.get("ROBOLAB_SLAM_ROOT"):
        repo = Path(os.environ["ROBOLAB_SLAM_ROOT"]).resolve()
    manifest = repo / "pyproject.toml"
    if manifest.is_file() and package in tomllib.loads(manifest.read_text()).get("project", {}).get(
        "scripts", {}
    ):
        return repo
    return None


def _invoke(package: str, project: Path, args: list[str]) -> Record:
    proc = subprocess.run(
        ["uv", "run", "--locked", "--project", str(project), package, *args],
        text=True,
        stdout=subprocess.PIPE,
        env={
            k: v
            for k, v in os.environ.items()
            if k not in {"VIRTUAL_ENV", "UV_PROJECT_ENVIRONMENT"}
        },
        check=True,
    )
    return json.loads(proc.stdout)


def describe() -> Record:
    """Include unavailable packages explicitly in a partial checkout."""
    loaded = installed()
    packages = {}
    unavailable: dict[str, str] = {}
    for name in PACKAGES:
        if name in loaded:
            packages[name] = [m.describe() for m in loaded[name]]
        else:
            try:
                if project := _project(name):
                    packages[name] = _invoke(name, project, ["methods"])["methods"]
                else:
                    unavailable[name] = "Missing package or compatible checkout"
            except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
                unavailable[name] = str(exc)
    return {"packages": packages, "unavailable": unavailable}


def trial(package: str, names: list[str], seed: int, config: Record, repeats: int) -> Record:
    if package not in PACKAGES:
        raise ValueError("Unknown package")
    methods = installed(package).get(package)
    if methods:
        catalog = registry(methods)
        if set(names) - catalog.keys():
            raise ValueError(f"Available methods: {', '.join(catalog)}")
        return execute(
            package,
            [catalog[key] for key in names] if names else methods,
            seed=seed,
            config=config,
            repeats=repeats,
        )
    project = _project(package)
    if project is None:
        raise ValueError(f"Install {package} or provide its sibling checkout")
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / "options.json"
        path.write_text(json.dumps(config, allow_nan=False))
        args = ["benchmark", "--seed", str(seed), "--config", str(path), "--repeats", str(repeats)]
        if names:
            args.extend(["--methods", *names])
        return _invoke(package, project, args)

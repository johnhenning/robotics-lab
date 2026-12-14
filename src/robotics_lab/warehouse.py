"""Run one existing closed-loop simulation from a trusted editable stack checkout."""

import argparse
import json
import os
import shutil
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from .supervision import validate_workflow

_ROOT = Path(__file__).resolve().parents[2]
# Studio and both headless launchers share these names. First choice preserves the baseline.
WAREHOUSE_METHODS = {
    "backend": ["cpp", "python"],
    "estimation": ["median", "trimmed-mean"],
    "belief": ["gaussian", "robust"],
    "perception": ["standard", "calibrated", "fixed-gap"],
    "prediction": ["adaptive", "linear", "quadratic"],
    "planning": ["reactive", "pass-memory"],
}
_CHOICES = {
    "safety": ("legacy", "supervised"),
    "reasoning": ("baseline", "agent", "apple"),
    "mode": ("original", "changed", "traffic", "crossing"),
    "controller": ("baseline", "gentle", "pid", "lqr", "mpc"),
    "guidance": ("local", "interactive"),
    "obstacle": ("scenario", "seeded", "center", "clear", "north", "south"),
}
_FLAGS = ("paced", "pass_memory", "calibrated_segmenter")


def resolve_methods(
    overrides: dict[str, str], *, pass_memory: bool = False, calibrated_segmenter: bool = False
) -> dict[str, str]:
    """Validate choices and translate the original opt-in switches without changing defaults."""
    if overrides.keys() - WAREHOUSE_METHODS.keys():
        raise ValueError("Unknown warehouse method setting")
    choices = {}
    for key, allowed in WAREHOUSE_METHODS.items():
        value = overrides.get(key, allowed[0])
        if value not in allowed:
            raise ValueError(f"{key} must be one of {allowed}")
        choices[key] = value
    for flag, key, name in (
        (pass_memory, "planning", "pass-memory"),
        (calibrated_segmenter, "perception", "calibrated"),
    ):
        if type(flag) is not bool:
            raise ValueError("Expected a boolean warehouse switch")
        if flag:
            if key in overrides and choices[key] != name:
                raise ValueError(f"Conflicting {key} settings")
            choices[key] = name
    return choices


def add_method_arguments(parser: argparse.ArgumentParser) -> None:
    """Expose the same bounded set of alternatives on both simulation commands."""
    for key, allowed in WAREHOUSE_METHODS.items():
        parser.add_argument("--" + key, choices=allowed, default=argparse.SUPPRESS)


def _arguments(options: dict[str, Any]) -> list[str]:
    if not isinstance(options, dict) or options.keys() - {
        *_CHOICES,
        *WAREHOUSE_METHODS,
        *_FLAGS,
        "seed",
        "noise",
        "dropout",
        "delay",
    }:
        raise ValueError("Expected a warehouse configuration with known options only")
    for key, allowed in _CHOICES.items():
        if key in options and options[key] not in allowed:
            raise ValueError(f"{key} must be one of {allowed}")
    for key, maximum in (("seed", 2**32 - 1), ("delay", 540)):
        value = options.get(key, 0)
        if type(value) is not int or not 0 <= value <= maximum:
            raise ValueError(f"{key} must be an integer in [0, {maximum}]")
    for key in ("noise", "dropout"):
        value = options.get(key, 0)
        if type(value) not in (int, float) or not 0 <= value <= 1:
            raise ValueError(f"{key} must be a number in [0, 1]")

    args = []
    for key in _FLAGS:
        if type(options.get(key, False)) is not bool:
            raise ValueError(f"{key} must be a boolean")
        if options.get(key):
            args.append("--" + key.replace("_", "-"))
    resolve_methods(
        {k: options[k] for k in WAREHOUSE_METHODS if k in options},
        pass_memory=options.get("pass_memory", False),
        calibrated_segmenter=options.get("calibrated_segmenter", False),
    )
    validate_workflow(
        options.get("safety", "supervised"),
        options.get("reasoning", "baseline"),
        options.get("paced", False),
    )
    for key in (
        *WAREHOUSE_METHODS,
        "safety",
        "reasoning",
        "controller",
        "guidance",
        "obstacle",
        "noise",
        "dropout",
        "delay",
    ):
        if key in options:
            args.extend(["--" + key, str(options[key])])
    return args


def _environment() -> dict[str, str]:
    env = os.environ.copy()
    env.pop("UV_PROJECT_ENVIRONMENT", None)
    if shutil.which("cargo"):
        return env
    toolchain = _ROOT.parent / "robotics-core" / ".toolchain"
    local = toolchain / "cargo"
    home = Path(env.get("CARGO_HOME", Path.home() / ".cargo"))
    for directory in (
        home / "bin",
        Path("/opt/homebrew/bin"),
        Path("/usr/local/bin"),
        local / "bin",
    ):
        if shutil.which("cargo", path=str(directory)):
            env["PATH"] = os.pathsep.join((str(directory), env.get("PATH", os.defpath)))
            if directory == local / "bin":
                env.setdefault("CARGO_HOME", str(local))
                env.setdefault("RUSTUP_HOME", str(toolchain / "rustup"))
            break
    return env


def simulate(options: dict[str, Any]) -> dict[str, Any]:
    """Return one complete navigation.trial log. Requires the sibling repositories."""
    args = _arguments(options)
    mode = options.get("mode", "crossing")
    seed = options.get("seed", 41)
    launcher = _ROOT / "run-navigation.sh"
    if not launcher.is_file() or not (_ROOT / "examples" / "navigation.py").is_file():
        raise RuntimeError(
            "Warehouse simulation requires an editable robotics-lab checkout with siblings"
        )
    with TemporaryDirectory(prefix="robolab-") as directory:
        output = Path(directory) / "trial"
        result = subprocess.run(
            ["sh", launcher, output, "--modes", mode, "--seeds", str(seed), *args],
            cwd=_ROOT,
            env=_environment(),
            stdout=subprocess.DEVNULL,
        )
        if result.returncode:
            raise RuntimeError(f"run-navigation.sh failed with exit status {result.returncode}")
        return json.loads((output / f"{mode}-{seed}.json").read_text())

"""Launch locked integration groups from a robotics-lab checkout.

Nested uv calls use stack/.venv by default. Set ROBOLAB_STACK_ENV to a
dedicated absolute or checkout-relative directory to isolate concurrent runs.
The parent CLI's UV_PROJECT_ENVIRONMENT and VIRTUAL_ENV are never forwarded.
"""

import hashlib
import os
import shutil
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

_TRANSPORT = {"navigation", "studio", "beliefs"}
_SUPERVISOR = {"navigation", "studio", "headers"}


def _cargo(root: Path, env: dict[str, str]) -> None:
    path = env.get("PATH", os.defpath)
    if shutil.which("cargo", path=path):
        return
    toolchain = root.parent / "robotics-core" / ".toolchain"
    local = toolchain / "cargo"
    standalone = toolchain / "standalone" / "bin"
    home = Path(env["HOME"]) if env.get("HOME") else Path.home()
    candidates = [
        home / ".cargo" / "bin",
        Path("/opt/homebrew/bin"),
        Path("/usr/local/bin"),
        standalone,
        local / "bin",
    ]
    if env.get("CARGO_HOME"):
        candidates.insert(0, Path(env["CARGO_HOME"]) / "bin")
    for directory in candidates:
        if not shutil.which("cargo", path=str(directory)):
            continue
        env["PATH"] = os.pathsep.join((str(directory), path))
        if directory in (standalone, local / "bin"):
            env["CARGO_HOME"] = env.get("CARGO_HOME") or str(local)
        if directory == local / "bin":
            env["RUSTUP_HOME"] = env.get("RUSTUP_HOME") or str(toolchain / "rustup")
        return


def environment(
    root: Path, *, group: str = "navigation", env: dict[str, str] | None = None
) -> dict[str, str]:
    """Prepare an isolated child environment, applying caller overrides to a copy."""
    child = os.environ.copy()
    if env is not None:
        child.update(env)
    active = child.pop("VIRTUAL_ENV", None)
    child.pop("UV_PROJECT_ENVIRONMENT", None)
    child.pop("ROBOLAB_SAFETY_INCLUDE", None)
    child.pop("ROBOLAB_SAFETY_DIGEST", None)

    # uv sync removes packages outside the requested dependency group. Even an
    # explicit override must avoid the running interpreter's environment.
    override = child.get("ROBOLAB_STACK_ENV")
    target = (root / (override or "stack/.venv")).resolve()
    if target == Path(sys.prefix).resolve() or (active and target == Path(active).resolve()):
        raise ValueError("Choose a separate ROBOLAB_STACK_ENV for the nested stack environment")
    if override:
        child["UV_PROJECT_ENVIRONMENT"] = str(target)

    if group in _TRANSPORT and not child.get("ROBOTICS_TRANSPORT"):
        _cargo(root, child)
    if group in _SUPERVISOR:
        child["OPENBLAS_NUM_THREADS"] = "1"
    return child


def _safety(root: Path, env: dict[str, str]) -> list[str]:
    configured = env.get("ROBOLAB_SAFETY")
    if configured == "":
        return []
    project = (root / (configured or "../robotics-safety")).resolve()
    manifest = project / "pyproject.toml"
    if configured is None and not manifest.is_file():
        return []
    include = project / "include"
    header = include / "robotics_safety" / "planar.hpp"
    if not manifest.is_file() or not header.is_file() or not header.stat().st_size:
        raise ValueError(
            f"Expected a robotics-safety checkout with include/robotics_safety/planar.hpp at {project}"
        )
    env["ROBOLAB_SAFETY_INCLUDE"] = str(include)
    env["ROBOLAB_SAFETY_DIGEST"] = hashlib.sha256(header.read_bytes()).hexdigest()
    return ["--with", str(project)]


def run(
    group: str,
    argv: Sequence[str],
    *,
    root: Path,
    env: dict[str, str] | None = None,
    stdout: int | None = None,
    cwd: Path | None = None,
) -> None:
    """Run argv through the locked stack project, optionally in the caller's directory."""
    root = root.resolve()
    child = environment(root, group=group, env=env)
    extras = _safety(root, child) if group in _SUPERVISOR else []
    project = "stack" if cwd is None else str(root / "stack")
    flags = ["--locked", "--group", group]
    wheel = child.get("ROBOTICS_TRANSPORT")
    if group in _TRANSPORT and wheel:
        # Resolve the rest of the group under the lock without compiling Rust.
        subprocess.run(
            [
                "uv",
                "sync",
                "--project",
                "stack",
                *flags,
                "--no-install-package",
                "robotics-transport",
            ],
            check=True,
            cwd=root,
            env=child,
            stdout=stdout,
        )
        flags = ["--no-sync", "--with", wheel]
    subprocess.run(
        ["uv", "run", "--project", project, *flags, *extras, *argv],
        check=True,
        cwd=cwd or root,
        env=child,
        stdout=stdout,
    )

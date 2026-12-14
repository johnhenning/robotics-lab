import hashlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch

import pytest

from robotics_lab import stack


@pytest.fixture
def root(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    for key in (
        "ROBOLAB_SAFETY",
        "ROBOLAB_STACK_ENV",
        "ROBOTICS_TRANSPORT",
        "CARGO_HOME",
        "RUSTUP_HOME",
    ):
        monkeypatch.delenv(key, raising=False)
    checkout = tmp_path / "lab checkout"
    (checkout / "stack").mkdir(parents=True)
    return checkout


def supervisor(project: Path) -> Path:
    header = project / "include" / "robotics_safety" / "planar.hpp"
    header.parent.mkdir(parents=True)
    (project / "pyproject.toml").touch()
    header.write_bytes(b"// supervisor\r\n")
    return header


def test_group_arguments_and_environment(root: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    argv = ("python", "a file.py", "--dest", "a; $(echo ignored)", "", "--", "*.json")
    monkeypatch.setenv("VIRTUAL_ENV", str(root / ".venv"))
    monkeypatch.setenv("UV_PROJECT_ENVIRONMENT", ".venv")
    monkeypatch.setenv("ROBOLAB_SAFETY_DIGEST", "stale")
    opts = {"ROBOLAB_SAFETY_INCLUDE": "stale", "RERUN_STRICT": "1", "ROBOLAB_SAFETY": "missing"}
    with patch.object(subprocess, "run") as launch:
        stack.run("corridor", argv, root=root, stdout=subprocess.DEVNULL, env=opts)
    launch.assert_called_once()
    cmd = launch.call_args.args[0]
    assert cmd == ["uv", "run", "--project", "stack", "--locked", "--group", "corridor", *argv]
    kwargs = launch.call_args.kwargs
    assert kwargs["check"] and not kwargs.get("shell") and kwargs["cwd"] == root
    assert kwargs["stdout"] == subprocess.DEVNULL
    child = kwargs["env"]
    assert "VIRTUAL_ENV" not in child and "UV_PROJECT_ENVIRONMENT" not in child
    assert "ROBOLAB_SAFETY_INCLUDE" not in child and "ROBOLAB_SAFETY_DIGEST" not in child
    assert child["RERUN_STRICT"] == "1"
    assert os.environ["UV_PROJECT_ENVIRONMENT"] == ".venv"
    assert opts["ROBOLAB_SAFETY_INCLUDE"] == "stale"


@pytest.mark.parametrize("group", ["navigation", "studio", "headers"])
def test_safety_discovery_and_digest(root: Path, group: str) -> None:
    project = root.parent / "robotics-safety"
    argv = ["python", "example.py"]
    with patch.object(subprocess, "run") as launch:
        stack.run(group, argv, root=root)
        assert "--with" not in launch.call_args.args[0]
        header = supervisor(project)
        for value in (b"first\r\n", b"next\n"):
            header.write_bytes(value)
            stack.run(group, argv, root=root)
            assert launch.call_args.args[0][-4:] == ["--with", str(project), *argv]
            env = launch.call_args.kwargs["env"]
            assert env["ROBOLAB_SAFETY_INCLUDE"] == str(project / "include")
            assert env["ROBOLAB_SAFETY_DIGEST"] == hashlib.sha256(value).hexdigest()
            assert env["OPENBLAS_NUM_THREADS"] == "1"
        stack.run(group, argv, root=root, env={"ROBOLAB_SAFETY": ""})
        assert "--with" not in launch.call_args.args[0]
        assert "ROBOLAB_SAFETY_DIGEST" not in launch.call_args.kwargs["env"]


def test_reject_incomplete_safety_before_sync(root: Path) -> None:
    project = root.parent / "robotics-safety"
    with patch.object(subprocess, "run") as launch:
        with pytest.raises(ValueError, match="planar.hpp"):
            stack.run("studio", ["python"], root=root, env={"ROBOLAB_SAFETY": "missing"})
        header = supervisor(project)
        header.write_bytes(b"")
        with pytest.raises(ValueError, match="planar.hpp"):
            stack.run("studio", ["python"], root=root, env={"ROBOTICS_TRANSPORT": "wheel"})
    launch.assert_not_called()


@pytest.mark.parametrize("group", ["navigation", "studio", "beliefs"])
def test_transport_wheel_and_caller_directory(root: Path, group: str) -> None:
    project = root / "custom supervisor"
    supervisor(project)
    options = {
        "ROBOLAB_STACK_ENV": ".venvs/trial",
        "ROBOLAB_SAFETY": project.name,
        "ROBOTICS_TRANSPORT": "prebuilt wheel.whl",
    }
    cwd = root.parent
    argv = ["python", str(root / "example.py"), "user input"]
    with patch.object(subprocess, "run") as launch, patch.object(shutil, "which") as search:
        stack.run(group, argv, root=root, env=options, cwd=cwd)
    search.assert_not_called()
    sync, execute = launch.call_args_list
    assert sync.args[0] == [
        "uv",
        "sync",
        "--project",
        "stack",
        "--locked",
        "--group",
        group,
        "--no-install-package",
        "robotics-transport",
    ]
    assert sync.kwargs["cwd"] == root
    safety = [] if group == "beliefs" else ["--with", str(project)]
    assert execute.args[0] == [
        "uv",
        "run",
        "--project",
        str(root / "stack"),
        "--no-sync",
        "--with",
        "prebuilt wheel.whl",
        *safety,
        *argv,
    ]
    assert execute.kwargs["cwd"] == cwd
    for call in (sync, execute):
        assert call.kwargs["check"] is True
        child = call.kwargs["env"]
        assert child["UV_PROJECT_ENVIRONMENT"] == str(root / ".venvs/trial")
        assert ("ROBOLAB_SAFETY_DIGEST" in child) == bool(safety)


def test_failed_sync_aborts_launch(root: Path) -> None:
    with (
        patch.object(subprocess, "run", side_effect=subprocess.CalledProcessError(2, "uv")) as call,
        pytest.raises(subprocess.CalledProcessError),
    ):
        stack.run("beliefs", ["python"], root=root, env={"ROBOTICS_TRANSPORT": "prebuilt.whl"})
    call.assert_called_once()


@pytest.mark.parametrize(
    "choice", ["path", "custom", "home", "brew", "system", "standalone", "local"]
)
def test_cargo_search(root: Path, choice: str) -> None:
    toolchain = root.parent / "robotics-core" / ".toolchain"
    options = {"HOME": str(root), "PATH": "/path", "CARGO_HOME": str(root / "custom")}
    directory = {
        "path": "/path",
        "custom": str(root / "custom/bin"),
        "home": str(root / ".cargo/bin"),
        "brew": "/opt/homebrew/bin",
        "system": "/usr/local/bin",
        "standalone": str(toolchain / "standalone/bin"),
        "local": str(toolchain / "cargo/bin"),
    }[choice]

    def find(name: str, *, path: str) -> str | None:
        assert name == "cargo"
        return f"{path}/cargo" if path == directory else None

    with patch.object(shutil, "which", side_effect=find):
        child = stack.environment(root, env=options)
    assert child["PATH"] == ("/path" if choice == "path" else directory + os.pathsep + "/path")
    assert child["CARGO_HOME"] == options["CARGO_HOME"]
    assert child.get("RUSTUP_HOME") == (str(toolchain / "rustup") if choice == "local" else None)


def test_protect_active_environment(root: Path) -> None:
    active = root / "cli"
    with (
        patch.object(subprocess, "run") as launch,
        pytest.raises(ValueError, match="ROBOLAB_STACK_ENV"),
    ):
        stack.run(
            "studio",
            ["python"],
            root=root,
            env={
                "VIRTUAL_ENV": str(active),
                "ROBOLAB_STACK_ENV": "stack/../cli",
            },
        )
    launch.assert_not_called()


@pytest.mark.skipif(shutil.which("uv") is None, reason="Requires uv")
def test_offline_locked_launcher(root: Path) -> None:
    """Run the real uv against an independent, dependency-free temporary project."""
    project = root / "stack"
    (project / "pyproject.toml").write_text(
        '[project]\nname="stack-fixture"\nversion="0.1"\nrequires-python=">=3.14"\n'
        "[dependency-groups]\ncorridor=[]\n[tool.uv]\npackage=false\n"
    )
    script = root / "snapshot.py"
    script.write_text(
        "import json, sys\nfrom pathlib import Path\n"
        "Path('result.json').write_text(json.dumps([sys.prefix, sys.argv[1:]]))\n"
    )
    env = stack.environment(
        root,
        group="corridor",
        env={
            "UV_CACHE_DIR": str(root / "cache"),
            "UV_PYTHON": sys.executable,
            "UV_OFFLINE": "1",
        },
    )
    subprocess.run(["uv", "lock", "--project", "stack"], cwd=root, check=True, env=env)
    parent = root / "parent-env"
    env.update(VIRTUAL_ENV=str(parent), UV_PROJECT_ENVIRONMENT=str(parent))
    args = ["a b", "--arg", "$HOME", "", "a; b"]
    stack.run("corridor", ["python", str(script), *args], root=root, env=env, cwd=root.parent)
    prefix, received = json.loads((root.parent / "result.json").read_text())
    assert Path(prefix).resolve() == project / ".venv"
    assert received == args
    assert not parent.exists()

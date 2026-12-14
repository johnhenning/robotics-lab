"""Shell-free public experiment dispatch, independent of optional simulator packages."""

import subprocess
from pathlib import Path
from unittest.mock import patch

import pytest

from robotics_lab import cli, experiments, stack


@pytest.mark.parametrize(
    "name,group,script",
    [
        ("drive", "studio", "benchmark_driving.py"),
        ("studio", "studio", "studio.py"),
        ("navigation", "navigation", "navigation.py"),
        ("conditions", "studio", "benchmark_conditions.py"),
    ],
)
def test_worker_options(
    name: str, group: str, script: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    words = ["--seeds", "41", "43", "--output", "a file; $value.json"]
    with patch.object(stack, "run") as run:
        cli.main([name, *words])
        run.assert_called_once_with(
            group,
            ["python", str(experiments._ROOT / "examples" / script), *words],
            root=experiments._ROOT,
            cwd=tmp_path,
            env={"ROBOLAB_CLI_PROG": f"robolab {name}"},
        )
        cli.main([name, "--help"])
        assert run.call_args.args[1][-1] == "--help"


@pytest.mark.parametrize("suite", experiments.CHECKS)
def test_check(suite: str) -> None:
    with patch.object(stack, "run") as run:
        cli.main(["check", suite])
    script = experiments.CHECKS[suite]
    assert (experiments._ROOT / script).is_file()
    assert run.call_args.args == ("headers" if suite == "native" else "studio", ["python", script])


@pytest.mark.parametrize(
    "args",
    [
        ["check", "../../example"],
        ["check", "driving", "--extra"],
        ["scheduled", "bad"],
        ["methods", "--bogus"],
        ["simulate", "--bogus"],
        ["corridor", "bad"],
    ],
)
def test_invalid(args: list[str]) -> None:
    with patch.object(stack, "run") as run, pytest.raises(SystemExit) as failure:
        cli.main(args)
    assert failure.value.code == 2
    run.assert_not_called()


def test_child_exit(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    with (
        patch.object(stack, "run", side_effect=subprocess.CalledProcessError(17, ["uv"])),
        pytest.raises(SystemExit) as error,
    ):
        cli.main(["drive"])
    assert error.value.code == 17
    monkeypatch.setattr(experiments, "_ROOT", tmp_path)
    with patch.object(stack, "run") as run, pytest.raises(SystemExit) as missing:
        cli.main(["studio"])
    assert missing.value.code == 2
    run.assert_not_called()


@pytest.mark.parametrize("name", ["beliefs", "scheduled", "corridor"])
def test_verify_only_produced_files(
    name: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)

    def record(group: str, cmd: list[str], **kwargs: object) -> None:
        assert group == name
        if cmd[0] == "python":
            if name == "corridor":
                (tmp_path / "reports/corridor.rrd").touch()
            else:
                out = Path(cmd[2])
                out.mkdir(exist_ok=True)
                (out / "one.rrd").touch()
                (out / "other.json").touch()

    with patch.object(stack, "run", side_effect=record) as run:
        cli.main([name, "wheel file.whl"] if name == "beliefs" else [name])
    assert run.call_count == 2
    first, second = run.call_args_list
    assert second.args[1][:3] == ["rerun", "rrd", "verify"]
    assert len(second.args[1]) == 4 and second.args[1][-1].endswith(".rrd")
    if name == "beliefs":
        assert (
            first.kwargs["env"]
            == second.kwargs["env"]
            == {"RERUN_STRICT": "1", "ROBOTICS_TRANSPORT": str(tmp_path / "wheel file.whl")}
        )
    if name == "scheduled":
        assert first.args[1][-2:] == ["--policy", "edf"]


def test_cli_has_no_old_launcher_dependency() -> None:
    root = experiments._ROOT
    assert not (root / "stack" / "launch.sh").exists()
    for path in [
        *root.glob("run-*.sh"),
        root / "native/check.sh",
        root / ".github/workflows/test.yml",
    ]:
        content = path.read_text()
        assert "stack/launch.sh" not in content and "robolab " in content

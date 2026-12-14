import json
from pathlib import Path
from typing import Any
from unittest.mock import patch

import pytest
from robolab_methods import Method

from robotics_lab import artifacts, catalog, cli


def test_trial_apis(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    def call(*args: str) -> dict[str, Any]:
        cli.main(["--store", str(tmp_path), *args])
        return json.loads(capsys.readouterr().out)

    config = tmp_path / "paired.yaml"
    config.write_text("package: control-lab\nmethods: [a, b]\noptions: {offset: 2}\n")

    def workload(seed: int, options: dict[str, Any]) -> dict[str, Any]:
        return {"metrics": {"score": seed + options.get("offset", 0)}}

    methods = [Method(key, "test", workload) for key in ("a", "b")]
    with (
        patch.object(catalog, "installed", return_value={"control-lab": methods}),
        patch.object(catalog, "_project", return_value=None),
    ):
        assert len(call("methods")["packages"]["control-lab"]) == 2
        first = call("run", "--config", str(config))
        second = call("benchmark", "--package", "control-lab", "--methods", "a", "--repeats", "2")
        assert len(first["runs"]) == len(second["runs"]) == 2
        assert first["runs"][1]["metrics"]["score"] == 43
        saved = call("replay", "--experiment", first["experiment_id"])
        assert saved == json.loads(Path(first["path"]).read_text())
        result = call("compare", first["path"], second["experiment_id"])
        assert result["same_seed"] and not result["same_config"]
        with pytest.raises(FileExistsError):
            artifacts.save(saved, tmp_path)
        with pytest.raises(ValueError):
            artifacts.save({**saved, "experiment_id": "../malformed"}, tmp_path)
        with pytest.raises(SystemExit):
            call("compare", first["path"], first["experiment_id"])
        with pytest.raises(SystemExit):
            call("replay", "--experiment", first["path"], "--frame", "0")


def test_frame(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    data = {
        "mode": "crossing",
        "seed": 41,
        "config": {},
        "summary": {"samples": 1},
        "frames": [{"tick": 0}],
    }
    with patch.object(cli.warehouse, "simulate", return_value=data) as sim:
        cli.main(["--store", str(tmp_path), "simulate", "--scenario", "warehouse"])
        assert sim.call_args.args[0]["mode"] == "crossing"
    info = json.loads(capsys.readouterr().out)
    cli.main(
        ["--store", str(tmp_path), "replay", "--experiment", info["experiment_id"], "--frame", "0"]
    )
    assert json.loads(capsys.readouterr().out)["frame"] == data["frames"][0]
    assert data["frames"][0]["run_id"] == info["experiment_id"]


@pytest.mark.parametrize(
    "body",
    [
        "null",
        "package: not-installed",
        "package: control-lab\nmethods: [--plugin]",
        "scenario: ../x",
        "!!python/object/apply:print [x]",
    ],
)
def test_reject_config(tmp_path: Path, body: str) -> None:
    path = tmp_path / "invalid.yaml"
    path.write_text(body)
    with patch("subprocess.run") as launch, pytest.raises(SystemExit):
        cli.main(["run", "--config", str(path)])
    launch.assert_not_called()


def test_existing_recordings(tmp_path: Path) -> None:
    data = {"mode": "traffic", "seed": 4}
    frames = [{"tick": 0}]
    results = []
    for key, log in (
        ("old", dict(data, summary={"samples": 1}, frames=frames)),
        ("studio", dict(meta=dict(data, count=1, outcome=None), frames=frames)),
    ):
        path = tmp_path / f"{key}.json"
        path.write_text(json.dumps(log))
        row = artifacts.read(str(path), tmp_path)
        assert artifacts.replay(row, 0)["frame"] == frames[0]
        results.append(row)
    assert artifacts.compare(results)["same_config"] is None


def test_discovery_recovers_and_trial_isolated() -> None:
    with (
        patch.object(catalog, "installed", return_value={}),
        patch.object(catalog, "_project", return_value=Path(".")),
        patch.object(catalog, "_invoke", side_effect=OSError("missing")),
    ):
        assert "control-lab" in catalog.describe()["unavailable"]
    with (
        patch.object(catalog, "find_spec", return_value=None) as find,
        patch.object(catalog, "_project", return_value=None),
        pytest.raises(ValueError),
    ):
        catalog.trial("control-lab", ["pid"], 0, {}, 1)
    find.assert_called_once_with("control_lab")


def test_optional_provider_discovery(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    root = tmp_path / "robotics-lab"
    root.mkdir()
    (root / "pyproject.toml").touch()
    (root / "stack").mkdir()
    (root / "stack/uv.lock").touch()
    monkeypatch.setattr(catalog, "__file__", str(root / "src" / "robotics_lab" / "catalog.py"))
    optional = tmp_path / "robotics-safety"
    with patch.object(catalog, "installed", return_value={}):
        assert "robotics-safety" in catalog.describe()["unavailable"]
        optional.mkdir()
        (optional / "pyproject.toml").write_text(
            '[project.scripts]\nrobotics-safety="robotics_safety.methods:main"\n'
        )
        with patch.object(
            catalog, "_invoke", return_value={"methods": [{"name": "braking"}]}
        ) as launch:
            assert catalog.describe()["packages"]["robotics-safety"] == [{"name": "braking"}]
            launch.assert_called_once_with("robotics-safety", optional, ["methods"])

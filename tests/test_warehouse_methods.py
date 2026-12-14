"""Exercise method selection in the standalone launcher without optional simulator dependencies."""

from pathlib import Path
from unittest.mock import patch

import pytest

from robotics_lab import cli, warehouse


def test_original_switches() -> None:
    baseline = warehouse.resolve_methods({})
    assert baseline == dict(
        backend="cpp",
        estimation="median",
        belief="gaussian",
        perception="standard",
        prediction="adaptive",
        planning="reactive",
    )
    selected = warehouse.resolve_methods({}, pass_memory=True, calibrated_segmenter=True)
    assert selected == baseline | {"planning": "pass-memory", "perception": "calibrated"}
    assert (
        warehouse.resolve_methods(selected, pass_memory=True, calibrated_segmenter=True) == selected
    )


@pytest.mark.parametrize("key", warehouse.WAREHOUSE_METHODS)
def test_unsupported_before_launch(key: str) -> None:
    with patch("subprocess.run") as launch, pytest.raises(ValueError):
        warehouse.simulate({key: "module:plugin"})
    launch.assert_not_called()


def test_conflicting_aliases() -> None:
    with pytest.raises(ValueError, match="Conflicting perception"):
        warehouse.simulate(dict(calibrated_segmenter=True, perception="fixed-gap"))
    with pytest.raises(ValueError, match="Conflicting planning"):
        warehouse.simulate(dict(pass_memory=True, planning="reactive"))


def test_cli_forwarding(tmp_path: Path) -> None:
    choices = {k: names[-1] for k, names in warehouse.WAREHOUSE_METHODS.items()}
    args = [arg for k, v in choices.items() for arg in ("--" + k, v)]
    data = dict(mode="changed", seed=41, config=choices, summary={}, frames=[])
    with patch.object(warehouse, "simulate", return_value=data) as run:
        cli.main(["--store", str(tmp_path), "simulate", "--scenario", "changed", *args])
    assert choices.items() <= run.call_args.args[0].items()
    assert warehouse._arguments(choices) == args

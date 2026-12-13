import pytest

from robotics_lab import timeline


def test_timeline() -> None:
    assert timeline([0.0, 1.0]) == 2
    for bad in [[], [0.0, 0.0], [1.0, 0.9], [-0.1], [float("nan")]]:
        with pytest.raises(ValueError):
            timeline(bad)

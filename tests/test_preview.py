from pathlib import Path

import pytest

from robotics_lab._preview import stream
from robotics_lab.timing import nearest, preview_timeline


def test_nearest_clamps_and_prefers_earlier_ties() -> None:
    stamps = [1.0, 3.0, 4.0]
    assert [nearest(stamps, t) for t in (-1, 1, 2, 2.25, 3, 3.5, 4, 8)] == [0, 0, 0, 1, 1, 1, 2, 2]
    assert nearest([4.0], 99) == 0
    with pytest.raises(ValueError):
        nearest([], 0)
    with pytest.raises(ValueError):
        nearest(stamps, float("nan"))


def test_preview_grid_uses_only_common_time() -> None:
    samples = preview_timeline([0, 1.25], [1, 2])
    assert samples.count == 3
    assert list(samples) == [1.0, 1.1, 1.2]
    assert list(preview_timeline([0, 1], [1, 2])) == [1.0]
    assert list(preview_timeline([0, 0.2])) == [0.0, 0.1, 0.2]
    with pytest.raises(ValueError, match="overlap"):
        preview_timeline([0, 1], [2, 3])
    with pytest.raises(ValueError, match="Missing"):
        preview_timeline([])


def test_tum_index(tmp_path: Path) -> None:
    (tmp_path / "rgb.txt").write_text("# RGB\n\n1.25 rgb/a.png\n1.75 rgb/b.png\n")
    stamps, paths = stream(tmp_path, "rgb")
    assert stamps == [1.25, 1.75]
    assert paths == [tmp_path.resolve() / "rgb" / f"{key}.png" for key in "ab"]


@pytest.mark.parametrize("entry", ["", "nan a", "inf a", "1 a\n1 b", "2 a\n1 b", "1 ../a"])
def test_invalid_tum_index(tmp_path: Path, entry: str) -> None:
    (tmp_path / "depth.txt").write_text(entry)
    with pytest.raises(ValueError):
        stream(tmp_path, "depth")

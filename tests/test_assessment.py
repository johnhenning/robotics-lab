from typing import Any

import pytest

from robotics_lab.assessment import assess


def test_causal_denominators() -> None:
    track = dict(id=42, state=[5.2, -1.35], future=[[], [5.2, -0.725, 0.01, 0, 0.01]])
    frames: list[dict[str, Any]] = [
        dict(t=0, ego=[0, 0], objects=[track]),
        dict(t=0.5, ego=[0, 0], objects=[{**track, "id": 1}]),
        dict(t=1, ego=[0, 0], objects=[track]),
    ]
    scores = assess(frames)
    assert scores["eligible"] == 2 and scores["observed"] == 2
    assert scores["forecast_count"] == scores["inside_95"] == 1
    assert scores["center_error_mean_m"] == pytest.approx(0)
    frames[2]["objects"].append(track)
    with pytest.raises(ValueError, match="Duplicate"):
        assess(frames)

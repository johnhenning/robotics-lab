"""Robotics experiment coordination."""

from collections.abc import Iterable
from math import isfinite


def timeline(times: Iterable[float]) -> int:
    """Check elapsed sensor times and count frames."""
    last = -1.0
    count = 0
    for t in times:
        if not isfinite(t) or t < 0 or t <= last:
            raise ValueError("Invalid sensor timeline")
        last = t
        count += 1
    if not count:
        raise ValueError("Empty sensor timeline")
    return count

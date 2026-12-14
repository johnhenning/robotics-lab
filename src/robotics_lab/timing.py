"""Experiment timestamp validation and preview sampling in seconds."""

from bisect import bisect_left
from collections.abc import Iterable, Iterator, Sequence
from dataclasses import dataclass
from math import isfinite

FPS = 10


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


def nearest(times: Sequence[float], t: float) -> int:
    """Clamp to the bounds of a sorted track and choose the earlier sample on a tie."""
    if not times or not isfinite(t):
        raise ValueError("Expected samples and a finite query time")
    i = bisect_left(times, t)
    if i == 0 or i == len(times):
        return 0 if i == 0 else i - 1
    return i - 1 if t - times[i - 1] <= times[i] - t else i


@dataclass(frozen=True)
class Timeline:
    start: float
    count: int

    def __iter__(self) -> Iterator[float]:
        for i in range(self.count):
            yield self.start + i / FPS


def preview_timeline(*tracks: Sequence[float]) -> Timeline:
    """Sample the common interval from its start, including the last complete step."""
    if not tracks or not all(tracks):
        raise ValueError("Missing samples")
    start = max(track[0] for track in tracks)
    end = min(track[-1] for track in tracks)
    if end < start:
        raise ValueError("Sensor tracks do not overlap")
    return Timeline(start, int((end - start) * FPS) + 1)

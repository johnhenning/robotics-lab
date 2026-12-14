"""Shared sensor sampling for video and registered depth previews."""

from bisect import bisect_left
from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

FPS = 10


def stream(source: Path, sensor: str) -> tuple[list[float], list[Path]]:
    """Read a TUM index and reject out-of-order samples and paths outside the sequence."""
    root = source.resolve()
    times: list[float] = []
    paths: list[Path] = []
    for line in (root / (sensor + ".txt")).read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        stamp, name = line.split()
        path = (root / name).resolve()
        t = float(stamp)
        if not path.is_relative_to(root) or not isfinite(t) or (times and t <= times[-1]):
            raise ValueError("Invalid path or timestamp")
        times.append(t)
        paths.append(path)
    if not times:
        raise ValueError("Missing samples")
    return times, paths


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


def timeline(*tracks: Sequence[float]) -> Timeline:
    """Sample the common interval from its start, including the last complete step."""
    if not tracks or not all(tracks):
        raise ValueError("Missing samples")
    start = max(track[0] for track in tracks)
    end = min(track[-1] for track in tracks)
    if end < start:
        raise ValueError("Sensor tracks do not overlap")
    return Timeline(start, int((end - start) * FPS) + 1)

"""Read local sensor indices for video and depth previews."""

from math import isfinite
from pathlib import Path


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

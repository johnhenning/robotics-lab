"""Build private, frame-aligned cloud previews from registered TUM Freiburg 1 RGB-D."""

import argparse
import json
import re
import struct
from bisect import bisect_left
from pathlib import Path

import numpy as np
from perception_lab.rgbd import Intrinsics, backproject
from PIL import Image

# TUM Freiburg 1 RGB pinhole approximation, no lens distortion correction.
CALIBRATION = Intrinsics(517.3, 516.5, 318.6, 255.3)


def stream(source: Path, sensor: str) -> tuple[list[float], list[Path]]:
    times, paths = [], []
    for line in (source / (sensor + ".txt")).read_text().splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        stamp, name = line.split()
        path = (source / name).resolve()
        t = float(stamp)
        if (
            not path.is_relative_to(source.resolve())
            or not np.isfinite(t)
            or (times and t <= times[-1])
        ):
            raise ValueError("Invalid path or timestamp")
        times.append(t)
        paths.append(path)
    if not times:
        raise ValueError("Missing samples")
    return times, paths


def nearest(times: list[float], t: float) -> int:
    i = bisect_left(times, t)
    return min((max(0, i - 1), min(len(times) - 1, i)), key=lambda j: abs(times[j] - t))


def build(source: Path, previews: Path, output: Path) -> None:
    if not re.fullmatch("rgbd_dataset_freiburg1_[a-z0-9_]+", source.name):
        raise ValueError("Expected Freiburg 1 source")
    key = "tum-" + source.name.removeprefix("rgbd_dataset_").replace("_", "-")
    meta = json.loads((previews / (key + ".json")).read_bytes())
    rt, rgb = stream(source, "rgb")
    dt, depth = stream(source, "depth")
    start = max(rt[0], dt[0])
    count = int((min(rt[-1], dt[-1]) - start) * 10) + 1
    if meta["key"] != key or meta["count"] != count or meta["fps"] != 10:
        raise ValueError("Video preview does not match the source timeline")
    output.mkdir(mode=0o700, parents=True, exist_ok=True)
    folder = output / (key + ".cloud")
    pending = folder.with_suffix(".building")
    pending.mkdir(mode=0o700)
    points = 0
    for i in range(count):
        t = start + i / 10
        r, d = nearest(rt, t), nearest(dt, t)
        with Image.open(rgb[r]) as color, Image.open(depth[d]) as ranges:
            if color.size != (640, 480) or ranges.size != color.size:
                raise ValueError("Unexpected resolution")
            cloud = backproject(
                np.asarray(ranges),
                np.asarray(color.convert("RGB")),
                CALIBRATION,
                units_per_meter=5000.0,
                stride=8,
                max_depth_m=5.0,
            )
        n = len(cloud.xyz)
        packed = np.empty(n, dtype=[("xyz", "<i2", 3), ("color", "u1", 3)])
        packed["xyz"] = np.rint(cloud.xyz * 1000)
        packed["color"] = cloud.rgb
        header = struct.pack("<4sIdd", b"RDC1", i, rt[r], dt[d])
        (pending / f"{i}.bin").write_bytes(header + packed.tobytes())
        points += n
    pending.rename(folder)
    print(key, count, points)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("previews", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("sources", type=Path, nargs="+")
    args = parser.parse_args()
    for source in args.sources:
        build(source, args.previews, args.output)

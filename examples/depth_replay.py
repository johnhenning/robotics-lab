"""Build private, frame-aligned cloud previews from registered TUM Freiburg 1 RGB-D."""

import argparse
import json
import re
import struct
from pathlib import Path

import numpy as np
from perception_lab.rgbd import Intrinsics, backproject
from PIL import Image

from robotics_lab._preview import stream
from robotics_lab.timing import FPS, nearest, preview_timeline

# TUM Freiburg 1 RGB pinhole approximation, no lens distortion correction.
CALIBRATION = Intrinsics(517.3, 516.5, 318.6, 255.3)


def build(source: Path, previews: Path, output: Path) -> None:
    if not re.fullmatch("rgbd_dataset_freiburg1_[a-z0-9_]+", source.name):
        raise ValueError("Expected Freiburg 1 source")
    key = "tum-" + source.name.removeprefix("rgbd_dataset_").replace("_", "-")
    meta = json.loads((previews / (key + ".json")).read_bytes())
    rt, rgb = stream(source, "rgb")
    dt, depth = stream(source, "depth")
    samples = preview_timeline(rt, dt)
    if meta["key"] != key or meta["count"] != samples.count or meta["fps"] != FPS:
        raise ValueError("Video preview does not match the source timeline")
    output.mkdir(mode=0o700, parents=True, exist_ok=True)
    folder = output / (key + ".cloud")
    pending = folder.with_suffix(".building")
    pending.mkdir(mode=0o700)
    points = 0
    for i, t in enumerate(samples):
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
    print(key, samples.count, points)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("previews", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("sources", type=Path, nargs="+")
    args = parser.parse_args()
    for source in args.sources:
        build(source, args.previews, args.output)

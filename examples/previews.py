"""Render paired sensor previews locally. Keep raw input and generated media private."""

import argparse
import io
import json
import re
import subprocess
import zipfile
from collections.abc import Callable
from pathlib import Path

import imageio_ffmpeg
import numpy as np
from PIL import Image

from robotics_lab._preview import stream
from robotics_lab.timing import FPS, Timeline, nearest, preview_timeline


def preview(
    root: Path,
    key: str,
    title: str,
    sensors: str,
    samples: Timeline,
    pair: Callable[[float], tuple[Image.Image, Image.Image]],
) -> None:
    if not re.fullmatch("[a-z0-9-]+", key):
        raise ValueError("Invalid sequence name")
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    path = root / (key + ".mp4")
    pending = root / (key + ".next.mp4")
    width, height = pair(samples.start)[0].size
    command = [
        imageio_ffmpeg.get_ffmpeg_exe(),
        "-loglevel",
        "error",
        "-nostdin",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{2 * width}x{height}",
        "-r",
        str(FPS),
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-threads",
        "2",
        "-preset",
        "veryfast",
        "-crf",
        "22",
        "-movflags",
        "+faststart",
        str(pending),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        assert encoder.stdin is not None
        with encoder.stdin as stream:
            for stamp in samples:
                left, right = pair(stamp)
                if left.size != (width, height) or left.size != right.size:
                    raise ValueError("Mismatched sensors")
                out = Image.new("RGB", (width * 2, height))
                out.paste(left)
                out.paste(right, (width, 0))
                stream.write(out.tobytes())
        if encoder.wait():
            raise RuntimeError("Video encoding failed")
    pending.replace(path)
    meta = dict(key=key, title=title, sensors=sensors, count=samples.count, fps=FPS)
    path.with_suffix(".json").write_text(json.dumps(meta))
    print(key, samples.count, flush=True)


def tum(source: Path, root: Path) -> None:
    rt, rgb = stream(source, "rgb")
    dt, depth = stream(source, "depth")

    def pair(t: float) -> tuple[Image.Image, Image.Image]:
        with Image.open(rgb[nearest(rt, t)]) as img:
            left = img.convert("RGB")
        with Image.open(depth[nearest(dt, t)]) as img:
            raw = np.asarray(img, dtype=np.float32)
        z = np.minimum(1, raw / 25000)
        color = np.stack([255 * (1 - z), 220 * (1 - abs(2 * z - 1)), 255 * z], axis=-1).astype(
            np.uint8
        )
        color[raw == 0] = 0
        return left, Image.fromarray(color)

    name = source.name.removeprefix("rgbd_dataset_").replace("_", "-")
    preview(
        root,
        "tum-" + name,
        "TUM RGB-D · " + name,
        "RGB   /   Depth · near red, far blue, missing black",
        preview_timeline(rt, dt),
        pair,
    )


def euroc(source: Path, root: Path, key: str) -> None:
    with zipfile.ZipFile(source) as z:
        names = sorted(
            n.split("/")[-1] for n in z.namelist() if re.fullmatch(r"mav0/cam0/data/[0-9]+\.png", n)
        )
        times = [int(n[:-4]) * 1e-9 for n in names]

        def pair(t: float) -> tuple[Image.Image, Image.Image]:
            name = names[nearest(times, t)]

            def camera(i: int) -> Image.Image:
                with Image.open(io.BytesIO(z.read(f"mav0/cam{i}/data/{name}"))) as im:
                    return im.convert("RGB")

            return camera(0), camera(1)

        preview(
            root,
            "euroc-" + key,
            "EuRoC MAV · " + key,
            "Left camera   /   Right camera",
            preview_timeline(times),
            pair,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--tum", nargs="+", type=Path)
    parser.add_argument("--euroc", type=Path)
    parser.add_argument("--sequence", default="v1-01-easy")
    args = parser.parse_args()
    for sequence in args.tum or []:
        tum(sequence, args.output)
    if args.euroc:
        euroc(args.euroc, args.output, args.sequence)

"""Evaluation for the scripted crossing fixture, run only after inference."""

from collections.abc import Sequence
from math import dist, isfinite, log, sqrt
from typing import Any

from .timing import timeline


def assess(frames: Sequence[dict[str, Any]]) -> dict[str, float]:
    """Pick one first-frame ID, never rematch it and keep the full denominator."""
    n = timeline(f["t"] for f in frames)
    start = frames[0]["objects"]
    if not start or frames[0]["t"] != 0:
        raise ValueError("Need an initial detection at time zero")
    identity = min(start, key=lambda o: dist(o["state"][:2], (5.2, -1.35)))["id"]
    poses = []
    errors = []
    hits = visible = eligible = 0
    for f in frames:
        t = f["t"]
        poses.append(dist(f["ego"][:2], (4 * t * 30 / 59, 0)))
        selected = [o for o in f["objects"] if o["id"] == identity]
        if len(selected) > 1:
            raise ValueError("Duplicate track ID")
        visible += bool(selected)
        if t + 0.5 > frames[-1]["t"] + 1e-9:
            continue
        eligible += 1
        if not selected or not selected[0]["future"]:
            continue
        # Second prediction is the isotropic 500 ms forecast.
        x, y, v, c, w = selected[0]["future"][1]
        if not all(map(isfinite, (x, y, v, c, w))) or v != w or c != 0 or v <= 0:
            raise ValueError("Invalid forecast")
        error = dist((x, y), (5.2, -1.35 + 1.25 * (t + 0.5)))
        errors.append(error)
        hits += error <= sqrt(-2 * log(0.05) * v)
    if not errors or not all(map(isfinite, poses)):
        raise ValueError("Missing scores")
    return dict(
        ego_rmse_m=sqrt(sum(x * x for x in poses) / n),
        initial_id=identity,
        observed=visible,
        frames=n,
        eligible=eligible,
        forecast_count=len(errors),
        center_error_mean_m=sum(errors) / len(errors),
        inside_95=hits,
    )

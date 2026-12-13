"""Causal synthetic scene replay. All times below are on the simulation clock."""

import json
import sys
from collections import defaultdict
from collections.abc import Callable, Iterable
from contextlib import closing
from dataclasses import dataclass
from math import cos, sin
from pathlib import Path
from typing import Any

import numpy as np
from perception_lab import ScanTracker
from prediction_lab import Forecast, predict
from robotics_belief import Gaussian, project_point
from robotics_core import Stamp
from robotics_core.transport import Channel
from robotics_sim import corridor
from robotics_viz import Recording, record

from robotics_lab.assessment import assess

EGO = (60, 135, 250)
SURFACE = (31, 170, 135)
ENTITY = (235, 136, 34)
FUTURE = (173, 105, 221)
Q = np.diag(np.square([0.016, 0.009, 0.004]))
R = np.diag(np.square([0.035, 0.025, 0.008]))


def crossing(t: float, origin: np.ndarray, rays: np.ndarray) -> np.ndarray:
    """Composite an analytical moving disc with the nearest MuJoCo returns."""
    center = [5.2, -1.35 + 1.25 * t] - origin[:2]
    ranges = np.linalg.norm(rays, axis=1)
    unit = rays / ranges[:, None]
    along = unit @ center
    disc = 0.22**2 - center @ center + along**2
    near = along - np.sqrt(disc.clip(min=0))
    visible = (disc >= 0) & (near > 0) & (near < ranges)
    return unit * np.where(visible, near, ranges)[:, None]


def snapshot(g: Gaussian) -> list[float]:
    return [*g.mean[:2], g.cov[0, 0], g.cov[0, 1], g.cov[1, 1]]


def group(log: Recording, name: str, rows: list[list[float]], color: tuple[int, int, int]) -> None:
    if not rows:
        log.clear(name)
        log.clear(name + "/interval")
        return
    pts = np.array(rows)
    log.points(name, np.column_stack([pts[:, :2], np.zeros(len(pts))]), color, 0.04)
    log.ellipses(name + "/interval", pts[:, :2], pts[:, [2, 3, 3, 4]].reshape(-1, 2, 2), color)


def sensor_queue() -> Channel:
    return Channel(
        frame="sensor",
        clock="sim",
        capacity=2,
        policy="fifo",
        max_age_ns=50_000_000,
        max_payload_bytes=65536,
    )


@dataclass(frozen=True)
class Scene:
    label: str
    scans: Iterable[tuple[float, np.ndarray, np.ndarray]]
    tracker: ScanTracker
    queue: Channel
    forecast: Callable[
        [list[tuple[int, tuple[float, float]]], tuple[float, ...]], tuple[Forecast, ...]
    ] = predict
    project: Callable[[Gaussian, np.ndarray, np.ndarray], Gaussian] = project_point


def scenario(out: Path, scene: Scene) -> None:
    rng = np.random.default_rng(41)
    tag = scene.label
    tracker = scene.tracker
    histories = defaultdict(list)
    ego = Gaussian(rng.multivariate_normal(np.zeros(3), R), R, 0)
    frames = []
    with closing(scene.queue) as q, record(out / (tag + ".rrd")) as log:
        for i, (t, origin, hits) in enumerate(scene.scans):
            ns = round(t * 1e9)
            # Only the measurement generator uses the scripted pose.
            local = crossing(t, origin, (hits - origin)[:, :2])
            local += rng.normal(0, 0.006, local.shape)
            if not q.send(i, Stamp("sensor", "sim", ns, ns), local.astype("<f4").tobytes()):
                raise RuntimeError("Saturated sensor queue")
            msg = q.receive(ns, "sim")
            if msg is None or msg.sequence != i:
                raise RuntimeError("Missing scan")
            xy = np.frombuffer(msg.payload, "<f4").reshape(-1, 2).astype(float)
            fix = i in (10, 45, 55)
            if i:
                delta = rng.multivariate_normal([4 / 59, 0, 0], Q)
                ego = ego.predict(delta, Q, ns, yaw_index=2)
            if fix:
                obs = rng.multivariate_normal([origin[0], origin[1], 0], R)
                ego = ego.update(Gaussian(obs, R, ns), yaw_index=2)
            x, y, yaw = ego.mean
            rotation = np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])
            world = xy @ rotation.T + ego.mean[:2]
            surfaces = [snapshot(scene.project(ego, p, np.eye(2) * 0.006**2)) for p in xy[::12]]
            tracks = tracker.update(
                msg.stamp.acquired_ns,
                [(float(a), float(b)) for a, b in xy],
                pose=(float(x), float(y), float(yaw)),
                now_ns=ns,
            )
            objects = []
            forecasts = []
            for tr in tracks:
                h = histories[tr.track_id]
                if h and ns - h[-1][0] > 34_000_000:
                    h.clear()
                h.append((ns, tr.position))
                del h[:-20]
                local_point = rotation.T @ (np.array(tr.position) - ego.mean[:2])
                current = scene.project(ego, local_point, np.eye(2) * 0.05**2)
                future = []
                if len(h) >= 6:
                    for f in scene.forecast(h, (0.25, 0.5, 1.0)):
                        v = f.sigma_m**2
                        future.append([*f.position, v, 0.0, v])
                    forecasts.append(future[1])
                objects.append(dict(id=tr.track_id, state=snapshot(current), future=future))
            log.time(t)
            log.points("scan", np.column_stack([world, np.zeros(len(world))]), SURFACE, 0.014)
            group(log, "returns", surfaces, SURFACE)
            group(log, "ego", [snapshot(ego)], EGO)
            log.heading("yaw", ego.mean, float(ego.cov[2, 2]), EGO, length=1.3)
            log.scalar("sigma/ego_x_m", float(np.sqrt(ego.cov[0, 0])))
            log.scalar("sigma/yaw_rad", float(np.sqrt(ego.cov[2, 2])))
            group(log, "tracks", [obj["state"] for obj in objects], ENTITY)
            group(log, "forecast_500ms", forecasts, FUTURE)
            frames.append(
                dict(
                    t=t,
                    ego=snapshot(ego),
                    yaw=yaw,
                    yaw_var=ego.cov[2, 2],
                    scan=world.tolist(),
                    surfaces=surfaces,
                    objects=objects,
                    fix=fix,
                )
            )
    stats = q.stats()
    if len(frames) != 60 or stats["delivered"] != 60 or stats["gaps"] or stats["expired"]:
        raise RuntimeError("Incomplete trial")
    if not frames[44]["ego"][2] > frames[45]["ego"][2] or not frames[44]["objects"]:
        raise RuntimeError("Missing fix contraction or entity estimates")
    if not any(obj["future"] for obj in frames[44]["objects"]):
        raise RuntimeError("No track histories")
    data: dict[str, Any] = dict(
        layout=tag,
        seed=41,
        clock="sim",
        frame="world",
        units="m",
        horizons=[0.25, 0.5, 1.0],
        transport=stats,
        frames=frames,
    )
    data["assessment"] = assess(frames)
    print(tag, data["assessment"])
    with (out / (tag + ".json")).open("x") as dest:
        json.dump(data, dest, allow_nan=False)
    print(tag, stats, "tracks at 44", [(o["id"], o["state"][:2]) for o in frames[44]["objects"]])


if __name__ == "__main__":
    for changed in (False, True):
        scene = Scene(
            "changed" if changed else "original",
            corridor(changed=changed),
            ScanTracker(),
            sensor_queue(),
        )
        scenario(Path(sys.argv[1]), scene)

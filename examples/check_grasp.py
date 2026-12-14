"""Exercise the local RGB tabletop controller in the Studio integration environment."""

from base64 import b64decode
from contextlib import closing
from json import dumps, loads
from math import dist, isclose
from unittest.mock import patch
from zlib import decompress

import numpy as np
from grasp import COLORS, HEIGHT, HZ, LIMIT, WIDTH, Grasp, Record, detect


def finish(sim: Grasp, times: list[float], *command: str) -> Record:
    """Run a single action, recording wall times separately from simulation time."""
    before = sim.data.time
    sim.command(*command)
    assert before == sim.data.time
    for _ in range(120):
        frame = sim.step()
        assert frame["done"] is None and frame["t"] == frame["tick"] / HZ
        assert isclose(frame["t"], sim.data.time, abs_tol=1e-10)
        times.append(frame["ms"])
        if frame["grasp"]["status"] != "running":
            return frame["grasp"]
    raise AssertionError(f"Unfinished action {command}")


def check_sensor(sim: Grasp) -> None:
    frame = sim.step()
    assert frame["tick"] == 0 and frame["backend"] == "mujoco"
    assert frame["done"] is None and frame["limit"] == LIMIT
    assert loads(dumps(frame, allow_nan=False)) == frame
    table = frame["grasp"]
    assert table["status"] == "idle" and not table["holding"]
    assert len(table["state"]) == len(table["control"]) == 6
    assert len(table["joints"]) == 5 and len(table["fingers"]) == 2
    camera = table["camera"]
    assert (camera["width"], camera["height"]) == (WIDTH, HEIGHT)
    png = b64decode(camera["image"], validate=True)
    assert png.startswith(b"\x89PNG\r\n\x1a\n") and png[37:41] == b"IDAT"
    rows = decompress(png[41 : 41 + int.from_bytes(png[33:37])])
    stride = WIDTH * 3 + 1
    assert len(rows) == HEIGHT * stride and rows[::stride] == bytes(HEIGHT)
    raw = b"".join(rows[i + 1 : i + stride] for i in range(0, len(rows), stride))
    assert raw == sim.image and detect(raw) == camera["detections"]
    assert len(camera["detections"]) == len(COLORS)
    for block in table["blocks"]:
        spot = next(d for d in camera["detections"] if d["color"] == block["color"])
        assert not block["zone"] and spot["pixels"] == 25
        assert dist((spot["x"], spot["y"]), (block["x"], block["y"])) < 0.0071


def check_sort(seed: int) -> list[float]:
    """Measure completion using the simulated poses strictly after each action."""
    times: list[float] = []
    with closing(Grasp(seed)) as sim:
        check_sensor(sim)
        placed = {}
        for index, color in enumerate(COLORS):
            # Alternate the preferred bin. Every third seed splits the load.
            reverse = index == 1 and seed % 3 == 0
            zone = "left" if bool(seed % 2) == reverse else "right"
            grasp = finish(sim, times, "pick", color)
            assert grasp["status"] == "complete" and grasp["holding"] == color, (seed, grasp)
            assert grasp["contacts"] == [color, color]
            assert 0.045 < grasp["aperture"] < 0.051
            cube = next(b for b in grasp["blocks"] if b["color"] == color)
            assert cube["z"] > 0.11 and not cube["zone"]
            placed[color] = zone
            release = finish(sim, times, "place", "", zone)
            assert release["status"] == "complete" and not release["holding"], (seed, release)
            assert not any(release["contacts"]) and release["aperture"] > 0.08
            for block in release["blocks"]:
                assert block["zone"] == placed.get(block["color"], "")
                assert abs(block["z"] - 0.025) < 0.001
                assert np.linalg.norm(sim.data.body(block["color"]).cvel) < 0.001
        assert sim.tick < LIMIT
    return times


def check_commands() -> None:
    with closing(Grasp(41)) as sim:
        check_sensor(sim)
        for bad in (
            ("pick", "pink", ""),
            ("place", "", "middle"),
            ("home", "blue", ""),
            ("run", "", ""),
        ):
            try:
                sim.command(*bad)
            except ValueError:
                continue
            raise AssertionError(bad)
        assert finish(sim, [], "place", "", "left")["status"] == "failed"
        sim.command("pick", "red")
        for _ in range(12):
            sim.step()
        try:
            sim.command("pick", "blue")
        except RuntimeError:
            pass
        else:
            raise AssertionError("Replaced an active command")
        sim.cancel()
        assert sim.step()["grasp"]["status"] == "idle"
        assert finish(sim, [], "pick", "red")["holding"] == "red"
        sim.command("place", "", "right")
        for _ in range(14):
            sim.step()
        sim.cancel()
        pose = sim.data.qpos[:4].copy()
        for _ in range(HZ):
            held = sim.step()["grasp"]
            assert held["status"] == "idle" and held["holding"] == "red"
        assert dist(pose, sim.data.qpos[:4]) < 0.005
        assert finish(sim, [], "place", "", "left")["status"] == "complete"
        assert finish(sim, [], "pick", "red")["holding"] == "red"
        assert finish(sim, [], "place", "", "right")["status"] == "complete"
        home = finish(sim, [], "home")
        assert home["status"] == "complete" and not home["holding"]
        assert dist(home["joints"][-1], (0, 0.1, 0.2)) < 0.005
        while sim.tick < LIMIT:
            frame = sim.step()
            assert frame["done"] == ("timeout" if sim.tick == LIMIT else None)
        try:
            sim.step()
        except RuntimeError:
            return
        raise AssertionError("Advanced beyond timeout")


def check_visual_policy() -> None:
    calls = []

    def policy(image: bytes, color: str) -> tuple[float, float]:
        calls.append(color)
        assert len(image) == WIDTH * HEIGHT * 3
        spot = next(s for s in detect(image) if s["color"] == color)
        return spot["x"], spot["y"]

    with closing(Grasp(41, policy=policy)) as sim:
        check_sensor(sim)
        pick = finish(sim, [], "pick", "blue")
        assert calls == ["blue"] and pick["holding"] == "blue"
        with closing(Grasp(41)) as baseline:
            check_sensor(baseline)
            assert finish(baseline, [], "pick", "blue") == pick

    # A wrong policy and a blind sensor must fail even with the true poses available to physics.
    with closing(Grasp(41, policy=lambda image, color: (0.34, 0.0))) as sim:
        check_sensor(sim)
        missed = finish(sim, [], "pick", "red")
        assert missed["status"] == "failed" and not missed["holding"]
    with patch("grasp._project", return_value=bytes(WIDTH * HEIGHT * 3)), closing(Grasp(41)) as sim:
        assert not sim.step()["grasp"]["camera"]["detections"]
        assert finish(sim, [], "pick", "red")["status"] == "failed"
    with closing(Grasp(41)) as sim:
        check_sensor(sim)
        assert finish(sim, [], "pick", "red")["holding"] == "red"
        with patch("grasp._project", return_value=bytes(WIDTH * HEIGHT * 3)):
            release = finish(sim, [], "place", "", "left")
            assert release["status"] == "failed" and not release["holding"]
            assert "not visible" in release["error"]
    with closing(Grasp(41)) as sim:
        check_sensor(sim)
        # Disable the vertical position servo before the descent.
        sim.model.actuator_gainprm[2, 0] = sim.model.actuator_biasprm[2, 1] = 0
        stuck = finish(sim, [], "pick", "red")
        assert stuck["status"] == "failed" and "waypoint" in stuck["error"]


if __name__ == "__main__":
    check_commands()
    check_visual_policy()
    seeds = [41, 0, 7, 999999, *range(100, 128)]
    samples = np.array([ms for seed in seeds for ms in check_sort(seed)])
    p50, p95, p99 = np.percentile(samples, [50, 95, 99])
    print(
        f"{len(seeds)} layouts, {len(seeds) * len(COLORS)} placements, {len(samples)} moving frames. "
        f"step ms p50={p50:.3f} p95={p95:.3f} p99={p99:.3f} max={max(samples):.3f}, "
        f"{np.sum(samples > 1000 / HZ)} misses at {HZ} Hz."
    )

"""Offline Spatial smoke checks. Run after prepare.py with uv run --project vla vla/check_simulator.py."""

import argparse
import base64
import io
import json
import time
from contextlib import closing

import numpy as np
from PIL import Image
from simulator import Simulator


def check_scene(task_id: int) -> None:
    """Exercise both views, relative motion and rejection before any inference."""
    with closing(Simulator(task_id=task_id, seed=41)) as sim:
        obs = sim.reset()
        assert sim.env.init_states is False and sim.env.control_mode == "relative"
        assert set(obs) == {
            "observation.state",
            "observation.images.camera1",
            "observation.images.camera2",
        }
        state = obs["observation.state"]
        assert state.shape == (8,) and np.isfinite(state).all()
        first = sim.frame()
        assert first["tick"] == 0 and first["done"] is None
        assert first["libero"]["task"] == sim.task
        assert first["libero"]["state"] == state.tolist()
        for i, view in enumerate(("overhead", "wrist"), start=1):
            rgb = obs[f"observation.images.camera{i}"]
            assert rgb.shape == (3, 256, 256) and rgb.dtype == np.float32
            assert 0 <= rgb.min() < rgb.max() <= 1 and rgb.std() > 0.02
            png = base64.b64decode(first["libero"][view], validate=True)
            with Image.open(io.BytesIO(png)) as thumb:
                assert thumb.format == "PNG" and thumb.size == (160, 160)
                expected = (rgb.transpose(1, 2, 0) * 255).round().astype(np.uint8)
                resized = Image.fromarray(expected).resize(thumb.size, Image.Resampling.BILINEAR)
                assert np.array_equal(np.asarray(thumb), np.asarray(resized))
        assert first["libero"]["overhead"] != first["libero"]["wrist"]
        for bad in (np.zeros(6), np.zeros((1, 7)), np.full(7, np.nan)):
            try:
                sim.step(bad)
            except ValueError:
                continue
            raise AssertionError("Accepted an invalid action")
        action = np.array([0.2, 0, 0, 0, 0, 0, -1], dtype=np.float32)
        for _ in range(3):
            obs = sim.step(action)
        final = sim.frame()
        assert final["tick"] == 3 and final["t"] == 0.15 and final["dt"] == 0.05
        assert final["libero"]["action"] == action.tolist()
        assert obs["observation.state"][0] > state[0]
        assert not sim.done and not sim.success
        if task_id == 0:
            sim.reset()
            assert first["libero"] == sim.frame()["libero"]
    print(f"PASS Spatial {task_id}  {sim.task}")


def check_absolute() -> None:
    """Match the initial scene and preserve valid rotations greater than one radian."""
    from benchmark import observation_hash

    with closing(Simulator(0, 41)) as relative:
        expected = observation_hash(relative.reset())
    with closing(Simulator(0, 41, "absolute")) as sim:
        obs = sim.reset()
        assert observation_hash(obs) == expected
        action = np.array([0, 0, 1, 3.1, 0, 0, -1], dtype=np.float32)
        for i, value in ((0, 2.1), (3, 4), (6, 1.1)):
            bad = action.copy()
            bad[i] = value
            try:
                sim.step(bad)
            except ValueError:
                continue
            raise AssertionError("Accepted an invalid absolute pose")
        sim.step(action)
        assert sim.tick == 1
        assert sim.frame()["libero"]["control_mode"] == "absolute"
        assert sim.frame()["libero"]["action"] == action.tolist()


def check_timing() -> None:
    """Measure physics, observations, PNG thumbnails and JSON, excluding inference and writes."""
    with closing(Simulator(task_id=0, seed=41)) as sim:
        sim.reset()
        action = np.array([0, 0, 0, 0, 0, 0, -1], dtype=np.float32)
        durations = []
        for _ in range(sim.limit):
            start = time.perf_counter()
            sim.step(action)
            json.dumps(sim.frame(), allow_nan=False)
            durations.append((time.perf_counter() - start) * 1_000)
        assert sim.tick == 280 and sim.done and sim.frame()["done"] == "timeout"
        try:
            sim.step(action)
        except RuntimeError:
            pass
        else:
            raise AssertionError("Accepted an action after timeout")
        print(
            f"Simulator with PNG and JSON, no inference, {sim.limit} ticks  "
            f"mean {np.mean(durations):.2f} ms  p95 {np.percentile(durations, 95):.2f} ms  "
            f"max {max(durations):.2f} ms  "
            f"30 Hz misses {sum(t > 1000 / 30 for t in durations)}"
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timing", action="store_true", help="Include a 280-step no-op rollout")
    args = parser.parse_args()
    check_absolute()
    for index in range(10):
        check_scene(index)
    if args.timing:
        check_timing()

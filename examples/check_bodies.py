"""Offline paired simulation checks. Run in the Studio worker environment.

Use early frames for differential checks. Learned policies feed float32
differences back into contact dynamics, so later traces can legitimately diverge.
"""

import json
from contextlib import closing
from math import isclose
from unittest.mock import patch

import numpy as np
import worker
from policies import DIGESTS, available
from worker import Body, Record


def reject_invalid() -> None:
    for mode, change in (
        ("ant", {"backend": "gpu"}),
        ("ant", {"policy": "unknown"}),
        ("swimmer", {"policy": "tqc"}),
        ("ant", {"policy": "ppo"}),
        ("humanoid", {"policy": "gait"}),
        ("swimmer", {"policy": "heading"}),
        ("swimmer", {"effort": -0.01}),
        ("ant", {"effort": 1.01}),
        ("ant", {"effort": True}),
        ("ant", {"effort": "0.3"}),
        ("humanoid", {"effort": float("nan")}),
    ):
        try:
            with closing(Body(mode, 41, {"policy": "wave", "effort": 0.3, **change})):
                raise AssertionError(f"Unexpectedly accepted {mode} {change}")
        except ValueError:
            pass


def native_step(body: Body) -> Record:
    """Count the extension calls and forbid Python fallback after reset."""
    assert body.env is None and body.native is not None
    with (
        patch.object(body, "native", wraps=body.native) as spy,
        patch.object(Body, "_python_step", side_effect=AssertionError),
        patch.object(worker.Actor, "action", side_effect=AssertionError),
        patch.object(worker, "capsule_geometry", side_effect=AssertionError),
        patch.object(worker, "controls", side_effect=AssertionError),
        patch.object(worker.gym, "make", side_effect=AssertionError),
    ):
        frame = body.step()
        spy.step.assert_called_once_with()
        return frame


def rollout(mode: str, policy: str, backend: str) -> list[Record]:
    options = {"policy": policy, "effort": 0.3, "backend": backend}
    frames = []
    total = 0.0
    with closing(Body(mode, 41, options)) as body:
        for tick in range(body.limit + 1):
            f = native_step(body) if backend == "cpp" and tick == 1 else body.step()
            assert f["tick"] == tick and f["decision"] == policy and f["backend"] == backend
            assert f["stamp_ns"] == round(f["t"] * 1e9)
            total += f["reward"]
            assert isclose(f["episode_return"], total, abs_tol=1e-10)
            if tick:
                assert f["steps"] > frames[-1]["steps"] and f["t"] > frames[-1]["t"]
            else:
                assert f["steps"] == f["reward"] == f["forward_m"] == f["t"] == 0
            if policy in DIGESTS:
                assert f["actor_sha256"] == DIGESTS[policy] and f["inference_ms"] >= 0
            else:
                assert "inference_ms" not in f
            frames.append(f)
            if f["done"]:
                break
        assert frames[-1]["done"] in ("timeout", "terminated")
        for target in (body, body.native):
            if target is not None:
                try:
                    target.step()
                except RuntimeError:
                    continue
                raise AssertionError("Advanced past terminal frame")

    json.dumps(frames, allow_nan=False)
    # Studio resets by constructing a new worker with the same options and seed.
    with closing(Body(mode, 41, options)) as fresh:
        for expected in frames[:2]:
            actual = fresh.step()
            for key in (
                "tick",
                "segments",
                "radii",
                "body",
                "forward_m",
                "lateral_m",
                "episode_return",
            ):
                assert actual[key] == expected[key], (mode, policy, backend, key)
    return frames


def compare(mode: str, policy: str) -> None:
    native, reference = (rollout(mode, policy, backend) for backend in ("cpp", "python"))
    learned = policy in DIGESTS
    count = 5 if learned else 12
    assert min(len(native), len(reference)) >= count
    for a, b in zip(native[:count], reference[:count], strict=True):
        for key in ("tick", "steps", "stamp_ns", "contacts", "done"):
            assert a[key] == b[key], (mode, policy, a["tick"], key)
        for key in (
            "segments",
            "radii",
            "body",
            "forward_m",
            "lateral_m",
            "reward",
            "episode_return",
        ):
            tol = 2e-5 if key == "segments" or learned else 1e-9
            np.testing.assert_allclose(
                a[key], b[key], atol=tol, rtol=0, err_msg=f"{mode} {policy} {key}"
            )
    print(
        mode,
        policy,
        count,
        *(
            f"{f['done']}@{f['tick']} {f['episode_return']:.3f}"
            for f in (native[-1], reference[-1])
        ),
    )


if __name__ == "__main__":
    reject_invalid()
    # A reproducible high-effort failure of the open-loop signal.
    for backend in ("cpp", "python"):
        for signal, expected in (("gait", "terminated"), ("heading", "timeout")):
            with closing(
                Body("ant", 609, dict(backend=backend, policy=signal, effort=0.6))
            ) as episode:
                while not (end := episode.step())["done"]:
                    pass
                assert end["done"] == expected and (signal != "heading" or end["forward_m"] > 5)
    print("mode policy matched_frames cpp_end return python_end return")
    for mode in ("ant", "swimmer", "humanoid"):
        for policy in [
            "passive",
            "pulse",
            "wave",
            *(available() if mode == "humanoid" else ["gait"]),
            *(["heading"] if mode == "ant" else []),
        ]:
            compare(mode, policy)

"""Offline paired simulation checks. Run in the Studio worker environment.

Use early frames for differential checks. Learned policies feed float32
differences back into contact dynamics, so later traces can legitimately diverge.
"""

import json
from contextlib import closing
from math import cos, isclose, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import worker
from policies import DIGESTS, REVISIONS, Actor, available, ramp_observation
from worker import Body, Record


def reject_invalid() -> None:
    for mode, change in (
        ("ant", {"backend": "gpu"}),
        ("ant", {"policy": "unknown"}),
        ("swimmer", {"policy": "tqc"}),
        ("ant", {"policy": "tqc-ramp"}),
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


def check_ramp() -> None:
    """Check frame rotation and checkpoint selection even without local weights."""
    obs = np.zeros(348)
    obs[[1, 22, 45, 49, 51, 175, 270]] = 1
    obs[[6, 26, 253]] = 2
    original = obs.copy()
    for step, angle in ((1, -0.00099), (100, -0.099), (200, -0.198), (201, -0.198)):
        rotated = ramp_observation(obs, step)
        np.testing.assert_allclose(rotated[1:5], [cos(angle / 2), 0, 0, sin(angle / 2)])
        for i in (22, 49, 51, 175, 270):
            np.testing.assert_allclose(rotated[i : i + 2], [cos(angle), sin(angle)])
        np.testing.assert_allclose(
            rotated[45:49], [cos(angle) ** 2, sin(angle) ** 2, 0, cos(angle) * sin(angle)]
        )
        np.testing.assert_array_equal(rotated[[6, 26, 253]], [2, 2, 2])
    np.testing.assert_array_equal(obs, original)
    with TemporaryDirectory() as folder, patch("policies.directory", return_value=Path(folder)):
        assert available() == []
        checkpoint = Path(folder) / "humanoid-tqc"
        checkpoint.mkdir()
        np.savez(checkpoint / "actor.npz", invalid=np.zeros(1))
        assert available() == ["tqc", "tqc-ramp"]
        with np.testing.assert_raises_regex(ValueError, "Unexpected actor weights"):
            Actor("tqc-ramp")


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
                assert f["revision"] == REVISIONS[policy]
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
    if policy == "tqc-ramp":
        for frames in (native, reference):
            end = frames[-1]
            assert end["actor_sha256"] == DIGESTS["tqc"] and end["revision"] == REVISIONS["tqc"]
            # Seed 41 smoke test. Both controllers must advance, not just stop drifting.
            assert end["steps"] == 1000 and end["forward_m"] > 60 and abs(end["lateral_m"]) < 4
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
    check_ramp()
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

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
from benchmark_conditions import diagnostics, push_step
from payload import BlindPayload
from policies import (
    DIGESTS,
    REVISIONS,
    Actor,
    available,
    compensate_ballast,
    mirror_observation,
    ramp_observation,
)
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
        ("ant", {"impulse_y": 1}),
        ("ant", {"payload": -1}),
        ("ant", {"friction": float("nan")}),
        ("swimmer", {"payload": 0.1}),
        ("humanoid", {"policy": "stride"}),
        ("humanoid", {"reset_noise": float("inf")}),
        ("humanoid", {"impulse_y": True}),
        ("humanoid", {"impulse_y": 31}),
        ("humanoid", {"impulse_y": 1, "impulse_step": 0}),
        ("humanoid", {"impulse_y": 1, "impulse_step": 1001}),
        ("humanoid", {"impulse_y": 1, "impulse_step": True}),
        ("humanoid", {"impulse_step": 40}),
        ("ant", {"policy": "tqc-track"}),
        ("ant", {"policy": "tqc-identify"}),
        ("humanoid", {"policy": "traction"}),
        ("swimmer", {"payload_offset_m": 0.05}),
        ("humanoid", {"payload_offset_m": -0.05}),
        ("humanoid", {"payload": 0.10, "payload_offset_m": 0.06}),
        ("swimmer", {"policy": "sprint"}),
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
        assert available() == [
            "tqc",
            "tqc-ramp",
            "tqc-soft",
            "tqc-ballast",
            "tqc-mirror",
            "tqc-track",
            "tqc-load",
            "tqc-identify",
        ]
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
    if policy in ("tqc-ramp", "tqc-soft", "tqc-ballast", "tqc-mirror", "tqc-track"):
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
            "control_rms",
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


def check_load() -> None:
    state = np.zeros(45)
    state[1] = 1
    estimator = BlindPayload()
    for invalid in (state[:44], np.zeros(348), np.zeros(45), np.full(45, np.nan)):
        with np.testing.assert_raises(ValueError):
            estimator.reconstruct(invalid)
    # Input validation cannot consume the first calibration observation.
    assert estimator.initial is None
    assert push_step(21, 39, 39) == 39
    assert [push_step(seed, 20, 100) for seed in (21, 22, 23)] == [100, 88, 77]
    if "tqc-load" not in available():
        return
    estimates = []
    for backend in ("cpp", "python"):
        with closing(
            Body(
                "humanoid",
                12101,
                dict(policy="tqc-load", effort=0.3, backend=backend, payload=0.15),
            )
        ) as episode:
            reset = episode.step()
            assert reset["estimated_payload"] is None and reset["load_gain"] == 1
            first = episode.step()
            estimate = first["estimated_payload"]
            assert 0.14 < estimate < 0.15 and 1.28 < first["load_gain"] < 1.30
            for _ in range(5):
                later = episode.step()
                assert (
                    later["estimated_payload"] == estimate
                    and later["load_gain"] == first["load_gain"]
                )
            estimates.append(estimate)
    assert isclose(*estimates, abs_tol=1e-6)


def check_conditions() -> None:
    test = np.arange(348, dtype=float)
    reflected = mirror_observation(test)
    np.testing.assert_array_equal(reflected[[23, 8, 28, 45 + 3]], [-23, 12, -28, -48])
    np.testing.assert_array_equal(mirror_observation(reflected), test)
    options = dict(backend="python", policy="passive", effort=0.3)
    with (
        closing(Body("humanoid", 41, options)) as stock,
        closing(Body("humanoid", 41, {**options, "payload": 0.1})) as loaded,
    ):
        observation = loaded.obs.copy()
        corrected, gain = compensate_ballast(loaded.obs)
        assert isclose(gain, 1.1)
        np.testing.assert_allclose(corrected, stock.obs, atol=1e-10, rtol=0)
        np.testing.assert_array_equal(observation, loaded.obs)
    for backend in ("cpp", "python"):
        with closing(
            Body(
                "ant",
                609,
                dict(backend=backend, policy="stride", effort=0.6, friction=0.4, payload=0.1),
            )
        ) as episode:
            while not (frame := episode.step())["done"]:
                assert frame["friction"] == 0.4 and frame["payload_kg"] > 0
            assert frame["steps"] == 450 and frame["forward_m"] > 30
            assert 0 < frame["control_rms"] <= 1
        if "tqc-soft" not in available():
            continue
        # Same reset and push. Exact parity is only expected before the velocity trigger.
        traces = []
        for candidate in ("tqc-soft", "tqc-mirror"):
            with closing(
                Body(
                    "humanoid",
                    9001,
                    dict(backend=backend, policy=candidate, effort=0.3, impulse_y=-15),
                )
            ) as episode:
                traces.append([episode.step() for _ in range(22)])
        assert all(x["body"] == y["body"] for x, y in zip(*traces, strict=True) if x["steps"] <= 40)
        assert traces[0][-1]["body"] != traces[1][-1]["body"]
        for policy, seed, load in (("tqc-soft", 4022, 0.0), ("tqc-ballast", 7201, 0.1)):
            with closing(
                Body(
                    "humanoid", seed, dict(backend=backend, policy=policy, effort=0.3, payload=load)
                )
            ) as episode:
                while not (frame := episode.step())["done"]:
                    pass
                assert frame["steps"] == 1000 and frame["forward_m"] > 50
        # Odd pushes land on the first of a displayed pair of substeps.
        for at in (39, 40):
            with closing(
                Body(
                    "humanoid",
                    41,
                    dict(
                        backend=backend,
                        policy="tqc-soft",
                        effort=0.3,
                        impulse_y=-15,
                        impulse_step=at,
                    ),
                )
            ) as episode:
                for step in range(0, 47, 2):
                    frame = episode.step()
                    assert frame["steps"] == step and frame["impulse_step"] == at
                    assert frame["applied_y"] == (-15 if step == 40 else 0)
                    assert frame["impulse_y"] == -15
                    if episode.env is not None:
                        assert not episode.env.unwrapped.data.xfrc_applied.any()
        # Delayed correction must leave the recovery phase intact.
        options = dict(backend=backend, effort=0.3, impulse_y=-15)
        with (
            closing(Body("humanoid", 9001, dict(options, policy="tqc-mirror"))) as baseline,
            closing(Body("humanoid", 9001, dict(options, policy="tqc-track"))) as tracking,
        ):
            while True:
                a, b = baseline.step(), tracking.step()
                if a["steps"] <= 220:
                    assert a["body"] == b["body"] and a["control_rms"] == b["control_rms"]
                if a["done"] or b["done"]:
                    break
            assert a["steps"] == b["steps"] == 1000
            assert abs(b["lateral_m"]) < abs(a["lateral_m"]) and b["forward_m"] > 50


def check_traction() -> None:
    for backend in ("cpp", "python"):
        for mu, expected in ((0.3, "low"), (0.4, "blend"), (1.0, "sprint")):
            settings = dict(backend=backend, friction=mu, payload=0.1, effort=0.8)
            with (
                closing(Body("ant", 21801, dict(settings, policy="sprint"))) as sprint,
                closing(Body("ant", 21801, dict(settings, policy="traction"))) as adaptive,
            ):
                for tick in range(65):
                    a, b = sprint.step(), adaptive.step()
                    assert b["steps"] == tick and b["traction_mode"] == "sampling"
                    assert a["body"] == b["body"] and a["control_rms"] == b["control_rms"]
                chosen = native_step(adaptive) if backend == "cpp" else adaptive.step()
                assert chosen["steps"] == 65 and chosen["traction_mode"] == expected
                ratio = chosen["contact_ratio"]
                if expected == "low":
                    assert 0 <= ratio < 0.365
                elif expected == "blend":
                    assert 0.365 <= ratio < 0.58
                else:
                    assert ratio is None or ratio >= 0.58
                for _ in range(30):
                    frame = adaptive.step()
                    assert (frame["traction_mode"], frame["contact_ratio"]) == (expected, ratio)


def check_identification() -> None:
    # Diagnostics can run without weights. Missing and zero-mass positions are unobservable.
    rows = [
        dict(
            policy="tqc-identify",
            lateral_m=y,
            conditions={"payload": p},
            identified_payload=p,
            identified_offset_m=x,
        )
        for y, p, x in ((3, 0, None), (2, 0.1, None), (1, 0.15, 0.02))
    ]
    report = diagnostics(rows)
    assert report["identified_offset_m_count"] == 1 and report["identified_offset_m_mae_mm"] == 20
    assert report["final_drift_over_2m"] == 1 and report["final_drift_max_m"] == 3
    if "tqc-identify" not in available():
        return
    for backend in ("cpp", "python"):
        for load, offset in ((0.0, 0.0), (0.10, -0.05), (0.15, 0.05)):
            settings = dict(backend=backend, effort=0.3, payload=load, payload_offset_m=offset)
            with (
                closing(Body("humanoid", 24101, dict(settings, policy="tqc-load"))) as old,
                closing(Body("humanoid", 24101, dict(settings, policy="tqc-identify"))) as new,
            ):
                for tick in range(24):
                    a = old.step()
                    b = native_step(new) if backend == "cpp" and tick == 1 else new.step()
                    for key in (
                        "body",
                        "episode_return",
                        "control_rms",
                        "estimated_payload",
                        "load_gain",
                    ):
                        assert a[key] == b[key]
                    if not tick:
                        assert b["identified_payload"] is None and b["identified_offset_m"] is None
                    else:
                        assert abs(b["identified_payload"] - load) < 0.0001
                        if load:
                            assert abs(b["identified_offset_m"] - offset) < 0.0002
                        else:
                            assert b["identified_offset_m"] is None


if __name__ == "__main__":
    reject_invalid()
    check_ramp()
    check_load()
    check_traction()
    check_identification()
    check_conditions()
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
            *(["heading", "stride", "sprint", "traction"] if mode == "ant" else []),
        ]:
            compare(mode, policy)

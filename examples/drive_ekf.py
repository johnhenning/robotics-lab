"""Closed-loop differential-drive simulation with noisy wheel and landmark observations."""

import argparse
import json
from dataclasses import asdict
from math import atan2, cos, dist, hypot, pi, sin, sqrt
from pathlib import Path
from statistics import fmean
from tempfile import TemporaryDirectory

import numpy as np
from control_lab.drive import DifferentialDrive, Pose, PurePursuit
from numpy.typing import NDArray
from robotics_belief import Gaussian, ekf_predict, ekf_update, nees

Array = NDArray[np.float64]
Point = tuple[float, float]
DRIVE = DifferentialDrive(track_m=0.4, wheel_limit_mps=1.2)
HZ = 30
WHEEL_SD = 0.001  # metres per wheel increment
SENSOR_SD = np.array([0.03, 0.015])  # metres, radians
START_SD = np.array([0.03, 0.03, 0.04])
LANDMARKS = ((-1.0, 3.0), (5.0, -2.0))
PATHS = {
    "straight": [(0.0, 0.0), (5.0, 0.0)],
    "arc": [(2 * sin(i * pi / 128), 2 * (1 - cos(i * pi / 128))) for i in range(65)],
}


def motion(x: Array, travel: float, half: float) -> tuple[Array, Array, Array]:
    """Exact constant-twist arc and Jacobians w.r.t. pose and (travel, half turn)."""
    if abs(half) < 1e-5:
        sinc, derivative = 1 - half**2 / 6, -half / 3
    else:
        sinc = sin(half) / half
        derivative = (cos(half) - sinc) / half
    c, s = cos(x[2] + half), sin(x[2] + half)
    dx, dy = travel * sinc * c, travel * sinc * s
    f = np.array([[1, 0, -dy], [0, 1, dx], [0, 0, 1]])
    g = np.array(
        [[sinc * c, travel * derivative * c - dy], [sinc * s, travel * derivative * s + dx], [0, 2]]
    )
    return x + [dx, dy, 2 * half], f, g


def odometry(state: Gaussian, wheels: Array, stamp_ns: int) -> Gaussian:
    left, right = wheels
    travel = (right + left) / 2
    half = (right - left) / (2 * DRIVE.track_m)
    # Independent equal wheel variances make the sum and difference uncorrelated.
    _, _, g = motion(state.mean, travel, half)
    noise = g @ np.diag([1.0, DRIVE.track_m**-2]) @ g.T * (WHEEL_SD**2 / 2)

    def transition(x: Array) -> tuple[Array, Array]:
        predicted, f, _ = motion(x, travel, half)
        return predicted, f

    return ekf_predict(state, transition, noise, stamp_ns, yaw_index=2)


def observe(x: Array, landmark: Point) -> tuple[Array, Array]:
    dx, dy = landmark[0] - x[0], landmark[1] - x[1]
    d = hypot(dx, dy)
    if d < 1e-8:
        raise ValueError("Bearing undefined at landmark")
    h = np.array([[-dx / d, -dy / d, 0], [dy / d**2, -dx / d**2, -1]])
    return np.array([d, atan2(dy, dx) - x[2]]), h


def correct(prior: Gaussian, readings: list[Array]) -> Gaussian:
    for landmark, z in zip(LANDMARKS, readings, strict=True):
        fix = Gaussian(z, np.diag(SENSOR_SD**2), prior.stamp_ns, prior.frame)
        prior = ekf_update(prior, fix, lambda x: observe(x, landmark), yaw_index=2, bearing_index=1)
    return prior


def sensors(pose: Pose, rng: np.random.Generator) -> list[Array]:
    readings = []
    for lx, ly in LANDMARKS:
        dx, dy = lx - pose.x, ly - pose.y
        z = np.array([hypot(dx, dy), atan2(dy, dx) - pose.yaw]) + rng.normal(scale=SENSOR_SD)
        z[1] = (z[1] + pi) % (2 * pi) - pi
        readings.append(z)
    return readings


def trial(
    path: str, seed: int, *, landmarks: bool, output: Path | None = None
) -> dict[str, object]:
    policy = PurePursuit(PATHS[path])
    method = "ekf" if landmarks else "odometry"
    run_id = f"drive-{path}-{seed}-{method}"
    initial, encoder, beacon = np.random.default_rng(seed).spawn(3)
    state = Gaussian([0.0, 0.15, 0.2], np.diag(START_SD**2), 0)
    truth = Pose(*(state.mean + initial.normal(scale=START_SD)))
    errors, scores, frames = [], [], []
    command = policy.step(Pose(*state.mean))
    for tick in range(1, 451):
        stamp = round(tick * 1e9 / HZ)
        # Simulate the commanded interval, then produce observations at its end.
        v, w = command.speed_mps, command.yaw_rate
        truth = DRIVE.advance(truth, v, w, 1 / HZ)
        wheels = np.array(DRIVE.wheels(v, w)) / HZ + encoder.normal(scale=WHEEL_SD, size=2)
        readings = sensors(truth, beacon) if landmarks and tick % 5 == 0 else []
        state = odometry(state, wheels, stamp)
        if readings:
            state = correct(state, readings)
        command = policy.step(Pose(*state.mean))

        # Only evaluation and logging read the reference after estimation and control.
        reference = [truth.x, truth.y, truth.yaw]
        errors.append(dist(reference[:2], state.mean[:2]))
        scores.append(nees(state, reference, stamp_ns=stamp, frame="world", yaw_index=2))
        if output:
            frames.append(
                dict(
                    stamp_ns=stamp,
                    wheels_m=wheels.tolist(),
                    readings=[z.tolist() for z in readings],
                    estimate=state.mean.tolist(),
                    covariance=state.cov.tolist(),
                    next_command=asdict(command),
                    applied=[v, w],
                    reference=reference,
                    error_m=errors[-1],
                    nees=scores[-1],
                )
            )
        if command.complete:
            break
    summary: dict[str, object] = dict(
        run_id=run_id,
        path=path,
        seed=seed,
        estimator=method,
        ticks=len(errors),
        complete=command.complete,
        xy_rmse_m=sqrt(fmean(x * x for x in errors)),
        terminal_gap_m=dist((truth.x, truth.y), PATHS[path][-1]),
        mean_nees=fmean(scores),
    )
    if output:
        with (output / f"{run_id}.json").open("x") as f:
            json.dump(dict(summary=summary, frames=frames), f, allow_nan=False)
    return summary


def check() -> None:
    """Exercise both wheel Jacobians, the zero-turn limit and deterministic replay."""
    x = np.array([0.1, -0.2, 1.7])
    for half in (0.0, 0.025, -0.025):
        args = np.array([*x, 0.02, half])
        mean, f, g = motion(x, 0.02, half)
        expected = DRIVE.advance(Pose(*x), 0.02 * HZ, 2 * half * HZ, 1 / HZ)
        np.testing.assert_allclose(mean, [expected.x, expected.y, expected.yaw])
        for col, step in enumerate(np.eye(5) * 1e-6):
            lo, hi = args - step, args + step
            diff = (motion(hi[:3], *hi[3:])[0] - motion(lo[:3], *lo[3:])[0]) / 2e-6
            np.testing.assert_allclose(diff, np.hstack((f, g))[:, col], atol=1e-8)
    for landmark in LANDMARKS:
        _, h = observe(x, landmark)
        for col, step in enumerate(np.eye(3) * 1e-6):
            diff = (observe(x + step, landmark)[0] - observe(x - step, landmark)[0]) / 2e-6
            np.testing.assert_allclose(diff, h[:, col], atol=1e-8)
    for path in PATHS:
        paired = [trial(path, 41, landmarks=enabled) for enabled in (False, True)]
        assert all(row["complete"] for row in paired)
        with TemporaryDirectory() as folder:
            assert paired[1] == trial(path, 41, landmarks=True, output=Path(folder))
            recording = json.loads(next(Path(folder).glob("*.json")).read_bytes())
            state = Gaussian([0.0, 0.15, 0.2], np.diag(START_SD**2), 0)
            policy = PurePursuit(PATHS[path])
            for frame in recording["frames"]:
                state = odometry(state, np.array(frame["wheels_m"]), frame["stamp_ns"])
                if frame["readings"]:
                    state = correct(state, [np.array(z) for z in frame["readings"]])
                np.testing.assert_allclose(state.mean, frame["estimate"])
                np.testing.assert_allclose(state.cov, frame["covariance"])
                request = policy.step(Pose(*state.mean))
                assert request.speed_mps == frame["next_command"]["speed_mps"]
                assert request.yaw_rate == frame["next_command"]["yaw_rate"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[41])
    parser.add_argument("--output", type=Path)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    if args.check:
        check()
    if args.output:
        args.output.mkdir(parents=True, exist_ok=False)
    for scenario in PATHS:
        for seed in args.seeds:
            for enabled in (False, True):
                result = trial(scenario, seed, landmarks=enabled, output=args.output)
                print(json.dumps(result, allow_nan=False))

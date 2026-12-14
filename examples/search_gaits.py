# /// script
# requires-python = ">=3.14,<3.15"
# dependencies = ["gymnasium[mujoco]==1.4.0", "mujoco==3.17.0", "numpy==2.5.5"]
# ///
"""Search periodic open-loop gaits in local Gymnasium simulations only.

Use --check for a quick deterministic smoke test. A full run writes coefficients,
per-episode metrics, and a held-out comparison to a new output directory.
Training seeds 21–26 and evaluation seeds 301–320 are disjoint. The Ant search
region was narrowed after exploratory runs on earlier seeds. The metrics here
are development diagnostics. They do not establish robustness on other bodies.
"""

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import fmean, stdev
from typing import Any

import gymnasium as gym
import numpy as np

type Record = dict[str, Any]
TASKS = {"ant": "Ant-v5", "swimmer": "Swimmer-v5"}
TRAIN = tuple(range(21, 27))
HOLDOUT = tuple(range(301, 321))
STEPS = 450
EFFORTS = (0.1, 0.3, 0.6)


def decode(task: str, params: np.ndarray) -> Record:
    """Expand shared parameters into actuator order with bounded peak actions."""
    if task == "swimmer":
        freq, first, second, offset, lag = params
        return dict(
            frequency_hz=freq,
            bias=[0.0, 0.0],
            amplitude=[first, second],
            phase=[offset, offset + lag],
        )
    freq, hip, ankle, lift, offset, lag, rear, left_phase_pi = params
    bias, amplitude, phase = [], [], []
    # Ant-v5 hip and ankle motor pairs in order 4,1,2,3.
    for back, left in ((False, False), (False, True), (True, True), (True, False)):
        base = offset + rear * back + math.pi * left_phase_pi * left
        phase.extend([base + math.pi * left, base + lag + math.pi * back])
        bias.extend([0.0, -lift if back else lift])
        amplitude.extend([hip, ankle * (1 - abs(lift))])
    return dict(frequency_hz=freq, bias=bias, amplitude=amplitude, phase=phase)


def controls(
    policy: str,
    coeff: Record,
    effort: float,
    time: float,
    hi: np.ndarray,
    obs: np.ndarray | None = None,
) -> np.ndarray:
    if policy == "passive":
        return np.zeros_like(hi)
    if policy == "pulse":
        u = np.zeros_like(hi)
        u[0] = float(time < 0.15)
    elif policy == "wave":
        u = np.sin(2 * math.pi * time + np.arange(len(hi)) * 0.8)
    elif policy in ("gait", "heading"):
        theta = 2 * math.pi * coeff["frequency_hz"] * time
        u = np.array(
            [
                b + a * math.sin(theta + p)
                for b, a, p in zip(coeff["bias"], coeff["amplitude"], coeff["phase"], strict=True)
            ]
        )
    else:
        raise ValueError("Unknown controller")
    command = u * effort * hi
    if policy == "heading":
        # The four hip motors produce a reaction torque on the torso.
        if obs is None or obs.shape != (105,) or not np.isfinite(obs).all():
            raise ValueError("Expected a finite Ant-v5 observation")
        w, x, y, z = map(float, obs[1:5])
        yaw = math.atan2(2 * (w * z + x * y), w * w + x * x - y * y - z * z)
        command[::2] += effort * max(-0.1, min(0.1, 0.8 * yaw + 0.03 * float(obs[18])))
    return command


def rollout(
    env: gym.Env, seed: int, policy: str, coeff: Record, effort: float, steps: int
) -> Record:
    env.reset(seed=seed)
    sim: Any = env.unwrapped
    data = sim.data
    hi = sim.model.actuator_ctrlrange[:, 1]
    x0, y0 = data.qpos[:2]
    total = power = 0.0
    for k in range(steps):
        action = controls(policy, coeff, effort, data.time, hi)
        _, reward, terminated, truncated, _ = env.step(action)
        total += float(reward)
        power += float(action @ action)
        if terminated or truncated:
            break
    return dict(
        reward=total,
        forward_m=float(data.qpos[0] - x0),
        lateral_m=float(data.qpos[1] - y0),
        fall=bool(terminated),
        steps=k + 1,
        survival_s=float(data.time),
        rms=math.sqrt(power / ((k + 1) * len(hi))),
        sum_sq=power,
    )


def fit_ant(env: gym.Env) -> Record:
    """Favor straight travel at default effort while penalizing high-effort falls."""
    rng = np.random.default_rng(1703)
    # The last dimension is a fixed half-cycle left/right phase offset.
    configs = rng.uniform(
        [1.1, 0.29, 0.16, -0.15, -3.14, -3.1, -3.35, 1.0],
        [1.85, 0.53, 0.37, -0.04, -2.6, -2.3, -2.92, 1.0],
        (105, 8),
    )

    def score(p: np.ndarray, seeds: tuple[int, ...]) -> float:
        coeff = decode("ant", p)
        value = 0.0
        for effort, weight in ((0.3, 1.0), (0.6, 0.4)):
            for seed in seeds:
                row = rollout(env, seed, "gait", coeff, effort, STEPS)
                value += weight * (row["reward"] - 22 * abs(row["lateral_m"]) - 1500 * row["fall"])
        return value

    finalists = sorted(configs, key=lambda p: score(p, TRAIN[:2]), reverse=True)[:12]
    return decode("ant", max(finalists, key=lambda p: score(p, TRAIN)))


def fit_swimmer(env: gym.Env) -> Record:
    """Rank 10 populations on rotating training pairs, then rescore full episodes."""
    rng = np.random.default_rng(914)
    pi = math.pi
    lo, hi = np.array([(0.15, 2.5), (0.2, 1), (0.2, 1), (-pi, pi), (-pi, pi)]).T

    def gait(p: np.ndarray) -> Record:
        return decode("swimmer", lo + (hi - lo) * p)

    def score(p: np.ndarray, seeds: tuple[int, ...], steps: int) -> float:
        rows = [rollout(env, s, "gait", gait(p), 0.3, steps) for s in seeds]
        values = [r["reward"] - 2 * abs(r["lateral_m"]) - steps * int(r["fall"]) for r in rows]
        return float(0.8 * np.mean(values) + 0.2 * min(values))

    archive = []
    pop = rng.random((72, 5))
    for generation in range(10):
        steps = 130 if generation < 5 else 215
        pair = (TRAIN[generation % 6], TRAIN[(generation + 1) % 6])
        elite = np.array(sorted(pop, key=lambda p: score(p, pair, steps), reverse=True)[:10])
        archive.extend(elite[:3])
        children = elite[rng.integers(0, 10, 58)] + rng.normal(size=(58, 5)) * (
            0.11 * (0.75**generation)
        )
        pop = np.vstack([elite[:5], np.clip(children, 0, 1), rng.random((9, 5))])
    return gait(max(np.unique(archive, axis=0), key=lambda p: score(p, TRAIN, STEPS)))


def evaluate(
    env: gym.Env, task: str, coeff: Record, runs: list[Record], summary: list[Record]
) -> None:
    """Gym return and position change include all steps up to the cap or termination."""
    for effort in EFFORTS:
        wave: list[Record] = []
        for policy in ("passive", "pulse", "wave", "gait"):
            params = dict(task=task, effort=effort, policy=policy)
            group = [
                dict(**params, seed=s, **rollout(env, s, policy, coeff, effort, STEPS))
                for s in HOLDOUT
            ]
            runs.extend(group)
            row: Record = dict(**params, n=len(group), falls=sum(x["fall"] for x in group))
            for key in ("reward", "forward_m", "steps", "survival_s", "rms", "sum_sq"):
                row[key] = fmean(x[key] for x in group)
            row["reward_sd"] = stdev(x["reward"] for x in group)
            row["abs_lateral_m"] = fmean(abs(x["lateral_m"]) for x in group)
            row["wins_over_wave"] = None
            if policy == "wave":
                wave = group
            if policy == "gait":
                row["wins_over_wave"] = sum(
                    g["reward"] > w["reward"] for g, w in zip(group, wave, strict=True)
                )
            summary.append(row)


def check(env: gym.Env, task: str) -> None:
    """Check action dimensions, timing, effort, seeded replay and a zero-input control."""
    sim: Any = env.unwrapped
    assert max(1, round(1 / (30 * sim.dt))) == 1
    assert set(TRAIN).isdisjoint(HOLDOUT)
    p = [1.3, 0.4, 0.3, -0.1, -3, -2.6, -3, 1.0] if task == "ant" else [0.4, 0.9, 0.6, 0.5, -0.7]
    coeff = decode(task, np.array(p))
    assert len(coeff["bias"]) == sim.model.nu
    for t in (0.0, 0.1, 1.0, 12.0):
        action = controls("gait", coeff, 0.6, t, sim.model.actuator_ctrlrange[:, 1])
        assert action.shape == env.action_space.shape and np.max(np.abs(action)) <= 0.6
    trial = rollout(env, 42, "gait", coeff, 0.3, 12)
    assert trial == rollout(env, 42, "gait", coeff, 0.3, 12)
    assert trial["steps"] == 12 and math.isclose(trial["survival_s"], 12 * sim.dt)
    assert trial["rms"] > 0 and math.isfinite(trial["reward"])
    assert rollout(env, 42, "passive", coeff, 0.3, 12)["sum_sq"] == 0


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("reports/gaits"))
    parser.add_argument("--check", action="store_true", help="Only run local smoke tests")
    args = parser.parse_args()
    if not __debug__:
        parser.error("Enable assertions for smoke tests")
    if not args.check and args.output.exists():
        parser.error("Choose a fresh output directory")
    runs: list[Record] = []
    summary: list[Record] = []
    selected: Record = {}
    for task, environment in TASKS.items():
        with gym.make(environment) as env:
            check(env, task)
            if args.check:
                print(environment, "passed")
                continue
            selected[task] = fit_ant(env) if task == "ant" else fit_swimmer(env)
            evaluate(env, task, selected[task], runs, summary)
            print(environment, "complete", flush=True)
    if args.check:
        return
    args.output.mkdir(parents=True)
    (args.output / "gaits.json").write_text(
        json.dumps(selected, allow_nan=False, indent=2), encoding="utf-8"
    )
    for name, records in (("heldout.csv", runs), ("summary.csv", summary)):
        with (args.output / name).open("x", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)


if __name__ == "__main__":
    main()

"""Matched test of direct VLA control on held-out simulated tabletop layouts.

Each scene gets all six instructions from the same RGB and joint state. Repeat
with a blank camera for an ablation. Success requires physically lifting the
requested block and releasing it at rest in its requested destination.
"""

import json
from argparse import ArgumentParser
from contextlib import closing
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter_ns
from unittest.mock import patch

import numpy as np
from grasp import Grasp, Record
from grasp_vla import (
    CHUNK,
    COLORS,
    DEMONSTRATIONS,
    SIDES,
    Policy,
    demonstrations,
    instruction,
    start_pose,
    train,
)

SEEDS = range(45001, 45025)


def check_interfaces(policy: Policy) -> None:
    with closing(Grasp(41)) as sim, TemporaryDirectory() as tmp:
        state = sim.step()["grasp"]["state"]
        path = Path(tmp) / "temp.npz"
        policy.save(path)
        restored = Policy.load(path)
        phrase = instruction("green", "left")
        result = policy(sim.image, state, phrase)
        assert result.shape == (CHUNK, 6)
        np.testing.assert_array_equal(restored(sim.image, state, phrase), result)
        try:
            policy.save(path)
        except FileExistsError:
            pass
        else:
            raise AssertionError("Replaced existing checkpoint")
        other = Path(tmp) / "other.npz"
        np.savez(other, extra=np.zeros(2))
        try:
            Policy.load(other)
        except ValueError:
            pass
        else:
            raise AssertionError("Accepted wrong checkpoint schema")
        for args in ((b"", state, phrase), (sim.image, state, "move it"), (sim.image, [], phrase)):
            try:
                policy(*args)
            except ValueError:
                continue
            raise AssertionError("Accepted invalid policy input")
        for bad in ([], [float("nan")] * 6, [0.0] * 6, [2.0] * 6):
            try:
                sim.step_action(bad)
            except ValueError:
                continue
            raise AssertionError(f"Accepted invalid control {bad}")
        assert sim.tick == 0


def run(sim: Grasp, actions: np.ndarray, word: str, side: str) -> Record:
    lifted = False
    scene = cube = None
    for row in actions:
        frame = sim.step_action(row.tolist())
        scene = frame["grasp"]
        assert scene["action"] == "direct" and not frame["done"]
        cube = next(b for b in scene["blocks"] if b["color"] == word)
        if cube["z"] > 0.10 and scene["contacts"] == [word, word]:
            lifted = True
    assert scene is not None and cube is not None
    # Independent posthoc scoring. The policy never sees any of these values.
    release = (
        not any(scene["contacts"])
        and not scene["holding"]
        and cube["zone"] == side
        and abs(cube["z"] - 0.025) < 0.001
        and np.linalg.norm(sim.data.body(word).cvel) < 0.001
    )
    return dict(lifted=lifted, actual_zone=cube["zone"], success=bool(lifted and release))


def benchmark(policy: Policy) -> Record:
    rows = []
    latencies = []
    start_error = []
    nominal_error = []
    with closing(Grasp(0)) as home:
        neutral = home.step()["grasp"]["state"]
    for seed in SEEDS:
        varied = bool(seed % 2)
        reference = None
        for word in COLORS:
            for side in SIDES:
                phrase = instruction(word, side)
                record: Record = dict(seed=seed, varied=varied, instruction=phrase)
                for blind in (False, True):
                    with closing(Grasp(seed)) as sim:
                        state = start_pose(sim, seed) if varied else sim.step()["grasp"]["state"]
                        start = (sim.image, state)
                        if reference is None:
                            reference = start
                        assert reference == start
                        pixels = bytes(len(sim.image)) if blind else sim.image
                        begin = perf_counter_ns()
                        control = policy(pixels, state, phrase)
                        elapsed = (perf_counter_ns() - begin) / 1e6
                        if not blind:
                            latencies.append(elapsed)
                            if varied:
                                nominal = policy(pixels, neutral, phrase)
                                start_error.append(np.linalg.norm(control[0] - state))
                                nominal_error.append(np.linalg.norm(nominal[0] - state))
                        record["blank" if blind else "rgb"] = run(sim, control, word, side)
                rows.append(record)
    summary = dict(
        trials=len(rows),
        seeds=len(SEEDS),
        rgb_success=sum(row["rgb"]["success"] for row in rows),
        blank_success=sum(row["blank"]["success"] for row in rows),
        all_six=sum(all(r["rgb"]["success"] for r in rows if r["seed"] == seed) for seed in SEEDS),
        nominal_success=sum(r["rgb"]["success"] and not r["varied"] for r in rows),
        varied_success=sum(r["rgb"]["success"] and r["varied"] for r in rows),
        prediction_ms_p50=float(np.median(latencies)),
        prediction_ms_p95=float(np.percentile(latencies, 95)),
        measured_first_joint_error=float(np.mean(start_error)),
        neutral_first_joint_error=float(np.mean(nominal_error)),
    )
    return {"summary": summary, "trials": rows}


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, help="A local model. If omitted, train from scratch.")
    parser.add_argument("--output", type=Path, help="Fresh path for the optional JSON record.")
    args = parser.parse_args()
    policy = Policy.load(args.model) if args.model else train(demonstrations(DEMONSTRATIONS))
    check_interfaces(policy)
    # Disable segmentation even for replay annotations, and fail on any task-planner calls.
    with (
        patch("grasp.detect", return_value=[]),
        patch.object(Grasp, "command", side_effect=AssertionError),
    ):
        report = benchmark(policy)
    report["model_sha256"] = sha256(args.model.read_bytes()).hexdigest() if args.model else None
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x") as out:
            json.dump(report, out, allow_nan=False, indent=2)
    result = report["summary"]
    print(json.dumps(result, indent=2))
    assert result["rgb_success"] > result["blank_success"]
    assert result["measured_first_joint_error"] < result["neutral_first_joint_error"]


if __name__ == "__main__":
    main()

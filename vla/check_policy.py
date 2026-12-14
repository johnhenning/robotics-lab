"""Measure the first SmolVLA chunk's sensitivity to text and RGB without executing any action."""

import argparse
import hashlib
import json
import os
from contextlib import closing
from unittest.mock import patch

import numpy as np

SEED = 41
SCENE = 0
OTHER = 7


def rms(a: np.ndarray, b: np.ndarray) -> float:
    """Root mean squared change across ten clipped, normalized seven-axis commands."""
    return float(np.sqrt(np.mean(np.square(a.astype(np.float64) - b))))


def check(device: str) -> dict[str, object]:
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["HF_HUB_DISABLE_TELEMETRY"] = "1"
    os.environ["TOKENIZERS_PARALLELISM"] = "false"

    import torch
    from policy import Policy
    from prepare import POLICY, REVISION
    from simulator import Simulator

    # Capture one observation. Read only the other scene's metadata, never its pixels.
    with closing(Simulator(SCENE, SEED)) as scene:
        obs = scene.reset()
        task = scene.task
    with closing(Simulator(OTHER, SEED)) as other:
        alternative = other.task
    assert task != alternative
    blank = {
        key: np.zeros_like(value) if key.startswith("observation.images.") else value
        for key, value in obs.items()
    }

    policy = Policy(SEED, device)
    flow = policy.model.model
    draw = flow.sample_noise
    samples: list[torch.Tensor] = []

    def record_noise(shape: tuple[int, ...], device: torch.device) -> torch.Tensor:
        # Observe actual draws in LeRobot without replacing or replaying their values.
        noise = draw(shape, device)
        samples.append(noise.detach().cpu().clone())
        return noise

    def predict(inputs: dict[str, np.ndarray], text: str) -> np.ndarray:
        policy.reset(SEED)  # Includes torch.manual_seed, model queues and processor state.
        count = len(samples)
        actions = policy.chunk(inputs, text)
        assert actions.shape == (10, 7) and np.isfinite(actions).all()
        assert len(samples) == count + 1 and torch.equal(samples[0], samples[-1])
        return actions.copy()

    with patch.object(flow, "sample_noise", side_effect=record_noise):
        original = predict(obs, task)
        changed_text = predict(obs, alternative)
        changed_pixels = predict(blank, task)
        repeat = predict(obs, task)

    np.testing.assert_allclose(repeat, original, rtol=0, atol=1e-6)
    deltas = {
        "repeat": rms(original, repeat),
        "other_instruction": rms(original, changed_text),
        "black_cameras": rms(original, changed_pixels),
    }
    assert min(deltas["other_instruction"], deltas["black_cameras"]) > 1e-6
    return {
        "policy": POLICY,
        "revision": REVISION,
        "device": device,
        "seed": SEED,
        "scene": SCENE,
        "instruction": task,
        "other_instruction": alternative,
        "actions_shape": list(original.shape),
        "identical_noise_count": len(samples),
        "noise_sha256": hashlib.sha256(samples[0].numpy().tobytes()).hexdigest(),
        "repeat_max_abs": float(np.max(np.abs(original - repeat))),
        "rms_deltas": deltas,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", choices=("cpu", "mps"), default="cpu")
    print(json.dumps(check(parser.parse_args().device), indent=2, allow_nan=False))

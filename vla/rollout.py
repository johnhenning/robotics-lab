"""Run a pinned VLA policy in a LIBERO simulation with no robot interfaces."""

import argparse
import json
import os
import sys
from contextlib import closing
from pathlib import Path
from time import perf_counter
from typing import Any

from policies import MODELS

os.environ["HF_HUB_OFFLINE"] = "1"
os.environ["HF_HUB_DISABLE_TELEMETRY"] = "1"
os.environ["TOKENIZERS_PARALLELISM"] = "false"


def run(
    task: int,
    seed: int,
    text: str | None,
    device: str,
    stream: bool,
    output: Path | None,
    model: str = "smolvla",
) -> None:
    from simulator import Simulator

    if output and output.exists():
        raise FileExistsError("Choose a fresh output file")
    spec = MODELS[model]
    with closing(Simulator(task, seed, spec.mode)) as env:
        obs = env.reset()
        prompt = env.task if text is None else text.strip()
        if not prompt or len(prompt) > 180 or not prompt.isprintable():
            raise ValueError("Give a single short instruction")
        policy = None
        frames = []
        pending = []
        timings = []
        inference = 0.0
        start = perf_counter()
        while True:
            frame = env.frame()
            frame.update(
                model=model,
                decision=spec.label if env.tick else "Observe",
                inference_ms=inference,
                revision=spec.revision,
                backend="LIBERO + " + device.upper(),
            )
            if output:
                frames.append(frame)
            if stream:
                print(
                    "FRAME " + json.dumps(frame, allow_nan=False, separators=(",", ":")), flush=True
                )
                if not env.done and sys.stdin.readline().strip() != "next":
                    return
            elif not env.tick % 10 or env.done:
                print(
                    "Step",
                    env.tick,
                    frame["done"] or "running",
                    round(inference, 1),
                    "ms",
                    flush=True,
                )
            if env.done:
                break
            if not pending:
                if policy is None:
                    policy = spec.load(seed, device)
                    # Preserve the original Mac and CPU rollout RNG stream. CUDA
                    # comparisons restart the policy RNG after loading, as in benchmark.py.
                    if device == "cuda":
                        policy.reset(seed)
                before = perf_counter()
                pending = list(policy.chunk(obs, prompt))
                inference = (perf_counter() - before) * 1000
                timings.append(inference)
            else:
                inference = 0.0
            obs = env.step(pending.pop(0))
        summary = dict(
            task=env.task,
            task_id=task,
            text=prompt,
            seed=seed,
            device=device,
            model=model,
            control_mode=spec.mode,
            revision=spec.revision,
            steps=env.tick,
            seconds=perf_counter() - start,
            success=env.success,
            chunk_ms=timings,
        )
        if output:
            output.parent.mkdir(parents=True, exist_ok=True)
            with output.open("x") as f:
                json.dump(dict(summary, frames=frames), f, allow_nan=False, separators=(",", ":"))
        if not stream:
            print(json.dumps(summary, allow_nan=False))


def main() -> None:
    if len(sys.argv) == 1:
        req: dict[str, Any] = json.loads(sys.stdin.readline(2048))
        import torch

        device = "mps" if torch.backends.mps.is_available() else "cpu"
        if os.environ.get("ROBOLAB_VLA_CUDA") == "1":
            if not torch.cuda.is_available():
                raise RuntimeError("Testbench CUDA unavailable")
            device = "cuda"
        run(req["task"], req["seed"], req["text"], device, True, None, req.get("model", "smolvla"))
        return
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", choices=MODELS, default="smolvla")
    parser.add_argument("--task", type=int, choices=range(10), default=0)
    parser.add_argument("--seed", type=int, default=41)
    parser.add_argument("--text", help="Defaults to the chosen scene's objective")
    parser.add_argument("--device", choices=("cpu", "mps", "cuda"), default="cpu")
    parser.add_argument("--output", type=Path, help="Fresh local JSON file with both camera views")
    args = parser.parse_args()
    run(args.task, args.seed, args.text, args.device, False, args.output, args.model)


if __name__ == "__main__":
    main()

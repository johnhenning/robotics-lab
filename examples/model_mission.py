# /// script
# requires-python = ">=3.14,<3.15"
# dependencies = [
#     "control-lab",
#     "motion-planning-lab",
#     "perception-lab",
#     "prediction-lab",
#     "reasoning-lab[models]",
#     "robotics-belief",
#     "robotics-core",
#     "robotics-lab",
#     "robolab-warehouse",
#     "robotics-runtime",
#     "robotics-safety",
#     "robotics-sim",
#     "robotics-transport",
# ]
#
# [tool.uv.sources]
# control-lab = { path = "../../control-lab", editable = true }
# motion-planning-lab = { path = "../../motion-planning-lab", editable = true }
# perception-lab = { path = "../../perception-lab", editable = true }
# prediction-lab = { path = "../../prediction-lab", editable = true }
# reasoning-lab = { path = "../../reasoning-lab", editable = true }
# robotics-belief = { path = "../../robotics-belief", editable = true }
# robotics-core = { path = "../../robotics-core", editable = true }
# robotics-lab = { path = "..", editable = true }
# robolab-warehouse = { path = "../native" }
# robotics-runtime = { path = "../../robotics-runtime", editable = true }
# robotics-safety = { path = "../../robotics-safety", editable = true }
# robotics-sim = { path = "../../robotics-sim", editable = true }
# robotics-transport = { path = "../../robotics-core/native", editable = true }
# ///

"""Run a local supervised simulation with a typed Python model policy."""

import argparse
import json
import os
from contextlib import nullcontext
from pathlib import Path
from time import perf_counter
from typing import Any
from uuid import uuid4

os.environ.setdefault("PYDANTIC_AI_NO_VERSION_CHECK", "1")
os.environ.setdefault("PYDANTIC_AI_NO_BANNER", "1")

from navigation import trial
from pydantic_ai.models.test import TestModel
from reasoning_lab.models import ModelPolicy

from robotics_lab import artifacts
from robotics_lab.warehouse import WAREHOUSE_METHODS


def run_mission(
    policy: ModelPolicy | None,
    store: Path,
    seed: int = 41,
    *,
    mode: str = "changed",
    backend: str = "cpp",
) -> dict[str, Any]:
    """Drive only a local MuJoCo episode, record every frame and return the run summary."""
    run = trial(
        mode,
        seed,
        False,
        reasoning="model" if policy else "agent",
        model_policy=policy,
        pass_memory=True,
        guidance="interactive",
        controller="mpc",
        backend=backend,
    )
    identifier = uuid4().hex
    for frame in run["frames"]:
        frame["run_id"] = identifier
    return artifacts.save(
        dict(run, schema="robolab.navigation.v1", package="robotics-lab", experiment_id=identifier),
        store,
    )


def choose_policy() -> ModelPolicy:
    """No cloud requests unless an explicit provider is selected."""
    provider = os.environ.get("ROBOLAB_MODEL_PROVIDER", "test")
    name = os.environ.get("ROBOLAB_MODEL_NAME")
    if provider == "test":
        return ModelPolicy(
            TestModel(custom_output_args={"action": "replan"}),
            provider="test",
            name="scripted-replan",
        )
    if provider == "chatgpt":
        return ModelPolicy.chatgpt(name)
    if provider in ("openai", "anthropic") and name:
        return ModelPolicy.api(provider, name)
    if provider == "system-one":
        if not name:
            raise ValueError("Select an installed decision model with ROBOLAB_MODEL_NAME")
        origin = os.environ.get("ROBOLAB_MODEL_URL", "http://127.0.0.1:11434")
        return ModelPolicy.decision(provider, name, base_url=origin)
    if provider in ("typesafe", "openai-decisions", "google-decisions"):
        return ModelPolicy.decision(provider, name)
    raise ValueError("Unknown provider or missing model name")


def paired_runs(store: Path, *, backend: str = "cpp") -> dict[str, Any]:
    """Run each decision policy on identical seeds. Limit repeated requests to local inference."""
    if os.environ.get("ROBOLAB_MODEL_PROVIDER", "test") not in ("test", "system-one"):
        raise ValueError("The multi-episode comparison supports only test and system-one")
    pairs = []
    for mode in ("changed", "crossing"):
        for seed in (41, 77, 137, 503):
            row: dict[str, Any] = dict(mode=mode, seed=seed, backend=backend)
            for label in ("lookahead", "model"):
                with choose_policy() if label == "model" else nullcontext() as policy:
                    start = perf_counter()
                    run = run_mission(policy, store, seed, mode=mode, backend=backend)
                    elapsed = perf_counter() - start
                    summary = run["summary"]
                    reasons = summary["agent_reasons"]
                    if reasons.get("Policy failed") or reasons.get("Invalid policy choice"):
                        raise RuntimeError(f"Failed model decision in {run['experiment_id']}")
                    row[label] = dict(
                        experiment_id=run["experiment_id"],
                        outcome=summary["outcome"],
                        frames=summary["samples"],
                        min_clearance_m=summary["min_clearance"],
                        elapsed_s=elapsed,
                        policy_calls=reasons.get("Policy selection", 0),
                        fallback_choices=reasons.get("Policy budget exhausted, using lookahead", 0),
                    )
                    if policy is not None:
                        row["provider"] = policy.provider
                        row["name"] = policy.name
            pairs.append(row)
    return dict(schema="robolab.paired-navigation.v1", experiment_id=uuid4().hex, pairs=pairs)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--compare", action="store_true", help="Pair eight local runs with lookahead"
    )
    parser.add_argument("--store", type=Path, default=Path("reports/experiments"))
    parser.add_argument("--backend", choices=WAREHOUSE_METHODS["backend"], default="cpp")
    args = parser.parse_args()
    if args.compare:
        paired = paired_runs(args.store, backend=args.backend)
        report = args.store / f"pairs-{paired['experiment_id']}.json"
        with report.open("x") as output:
            json.dump(paired, output, indent=2, allow_nan=False)
        print(json.dumps({**paired, "path": str(report)}, indent=2, allow_nan=False))
        return
    with choose_policy() as selected:
        result = run_mission(selected, args.store, backend=args.backend)
        print(json.dumps(result, indent=2, allow_nan=False))
        if selected.snapshot()["status"] == "failed":
            raise SystemExit("Provider failed. Review the saved fallback trace.")


if __name__ == "__main__":
    main()

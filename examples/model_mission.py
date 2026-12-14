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
# robotics-runtime = { path = "../../robotics-runtime", editable = true }
# robotics-safety = { path = "../../robotics-safety", editable = true }
# robotics-sim = { path = "../../robotics-sim", editable = true }
# robotics-transport = { path = "../../robotics-core/native", editable = true }
# ///

"""Run a local supervised simulation with a typed Python model policy."""

import json
import os
from pathlib import Path
from typing import Any
from uuid import uuid4

os.environ.setdefault("PYDANTIC_AI_NO_VERSION_CHECK", "1")
os.environ.setdefault("PYDANTIC_AI_NO_BANNER", "1")

from navigation import trial
from pydantic_ai.models.test import TestModel
from reasoning_lab.models import ModelPolicy

from robotics_lab import artifacts


def run_mission(policy: ModelPolicy, store: Path, seed: int = 41) -> dict[str, Any]:
    """Drive only a local MuJoCo episode, record every frame and return the run summary."""
    run = trial(
        "changed",
        seed,
        False,
        reasoning="model",
        model_policy=policy,
        pass_memory=True,
        guidance="interactive",
        controller="mpc",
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
    raise ValueError("Choose test, chatgpt, or an explicit API provider and model name")


if __name__ == "__main__":
    with choose_policy() as selected:
        result = run_mission(selected, Path("reports/experiments"))
        print(json.dumps(result, indent=2, allow_nan=False))
        if selected.snapshot()["status"] == "failed":
            raise SystemExit("Provider failed. Review the saved fallback trace.")

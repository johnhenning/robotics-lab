"""Check the live Studio worker, saved metadata and model trace in a local simulator."""

import json
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock

import numpy as np
from navigation import Episode, trial
from reasoning_lab.agent import PolicyBudgetExhausted
from robotics_viz.studio import Library, Session
from worker import local

from robotics_lab.warehouse import WAREHOUSE_METHODS, resolve_methods


def check_session() -> None:
    with TemporaryDirectory() as root:
        library = Library(Path(root))
        session = Session(
            Episode,
            library,
            {"Mac mini": local},
            supervision=True,
            warehouse_methods=WAREHOUSE_METHODS,
        )
        try:
            assert session.frames[0]["warehouse_methods"] == resolve_methods({})
            assert session.frames[0]["warehouse_methods"]["backend"] == "cpp"
            choices = {k: v[-1] for k, v in WAREHOUSE_METHODS.items()}
            for overrides in (
                choices,
                choices | dict(backend="cpp", prediction="linear", perception="calibrated"),
            ):
                session.reset("changed", 41, options=session.options | overrides)
                while not session.frames[-1]["done"]:
                    session.advance()
                assert session.frames[-1]["done"] == "goal"
                saved = session.command(dict(op="save", generation=session.generation))
                recording = library.read(saved["id"])
                assert overrides.items() <= recording["meta"]["options"].items()
                assert all(f["warehouse_methods"] == overrides for f in recording["frames"])
                assert all(f["safety"]["mode"] == "supervised" for f in recording["frames"])
                repeat = trial("changed", 41, False, **overrides)
                assert overrides.items() <= repeat["config"].items()
                for live, headless in zip(recording["frames"], repeat["frames"], strict=True):
                    for key in ("ego", "cov", "objects", "applied", "belief_update"):
                        assert live[key] == json.loads(json.dumps(headless[key]))
                print(overrides, len(recording["frames"]))
        finally:
            session.episode.close()


def check_injection() -> None:
    for backend in WAREHOUSE_METHODS["backend"]:
        native = backend == "cpp"
        episode = Episode("changed", 41, reasoning="agent", backend=backend)
        perturbed = Episode("changed", 41, reasoning="agent", backend=backend)
        try:
            agent = episode.agent
            if native:
                assert type(agent.pipeline).__module__ == "robolab_warehouse"
                assert episode.gate is None
                assert any(episode.step()["action"])
                continue
            parts = agent.components
            for stage in (
                parts.belief,
                parts.forecast,
                agent.control,
                agent.grid,
                agent.tracker,
                agent.planner,
            ):
                assert ("native" in type(stage).__module__) == native, type(stage)
            assert ("native" in episode.gate._supervise.__module__) == native
            # Increase uncertainty alone. Use the identical scan, pose and goal.
            baseline = episode.step()
            belief = Mock()
            belief.step.return_value = dict(
                mean=baseline["ego"],
                cov=[[0.02, 0.0], [0.0, 0.02]],
                fixes=0,
                nis=[],
                planner_margin=0.4,
                localized=False,
            )
            perturbed.agent.components = replace(perturbed.agent.components, belief=belief)
            uncertain = perturbed.step()
            belief.step.assert_called_once()
            np.testing.assert_array_equal(uncertain["scan"], baseline["scan"])
            np.testing.assert_array_equal(uncertain["ego"], baseline["ego"])
            assert any(baseline["action"]) and baseline["agent"]["evidence"]["localized"]
            assert not uncertain["agent"]["evidence"]["localized"]
            assert uncertain["decision"] == "relocalize" and not any(uncertain["action"])
        finally:
            episode.close()
            perturbed.close()


def check_observations() -> None:
    # Pair the same noisy observations while each variant still shares the initial pose.
    def observe(**methods: str) -> list[dict]:
        episode = Episode("changed", 41, noise=0.03, **methods)
        try:
            return [episode.step() for _ in range(110)]
        finally:
            episode.close()

    baseline = observe()
    for method, field in (
        ("estimation", "ego"),
        ("belief", "cov"),
        ("perception", "objects"),
        ("prediction", "objects"),
    ):
        for value in WAREHOUSE_METHODS[method][1:]:
            frames = observe(**{method: value})
            assert any(a[field] != b[field] for a, b in zip(baseline, frames, strict=True)), value
    # A detour affects the pass only once the cart is beside the obstacle.
    for planning, expected in (("reactive", "timeout"), ("pass-memory", "goal")):
        run = trial(
            "crossing",
            925,
            False,
            safety="legacy",
            guidance="interactive",
            obstacle="seeded",
            planning=planning,
        )
        assert run["summary"]["outcome"] == expected


def check_scores() -> None:
    # Simulate a provider retaining its last answer until the next request.
    policy = Mock(provider="injected", return_value="replan")
    scores = dict(probabilities=dict(hold=0.1, replan=0.9), confidence=0.9)
    policy.snapshot.side_effect = lambda: dict(
        provider="injected",
        name="fixture",
        limit=4,
        calls=policy.call_count,
        **(dict(scores, call_index=policy.call_count) if policy.call_count else {}),
    )
    run = trial("changed", 41, False, reasoning="model", model_policy=policy)
    selected = continued = 0
    for frame in run["frames"]:
        event = frame["agent"]
        model = event["model"]
        if event["reason"] == "Policy selection":
            selected += 1
            assert scores.items() <= model.items()
            assert model["call_index"] == model["calls"] == selected
        else:
            continued += int(model["calls"] > 0)
            assert not {"call_index", *scores} & model.keys()
    assert selected and continued
    assert not {"call_index", *scores} & run["summary"]["model"].keys()


def check_callback_failures() -> None:
    for result, reason in (
        (PolicyBudgetExhausted(), "Policy budget exhausted, using lookahead"),
        (ValueError("fixture"), "Policy failed"),
        ("turn", "Invalid policy choice"),
    ):
        policy = Mock(provider="injected", side_effect=[result])
        policy.snapshot.return_value = dict(provider="injected", name="fixture")
        episode = Episode("changed", 41, reasoning="model", model_policy=policy)
        try:
            for _ in range(100):
                frame = episode.step()
                if policy.called:
                    event = frame["agent"]
                    assert event["reason"] == reason
                    assert event["options"] == ["hold", "replan"]
                    if isinstance(result, PolicyBudgetExhausted):
                        costs = event["evidence"]["costs"]
                        assert event["action"] == min(costs, key=costs.__getitem__)
                    else:
                        assert event["action"] == "hold" and not any(frame["action"])
                    break
            policy.assert_called_once()
        finally:
            episode.close()


if __name__ == "__main__":
    check_injection()
    check_session()
    check_observations()
    check_scores()
    check_callback_failures()

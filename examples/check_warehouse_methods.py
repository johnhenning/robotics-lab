"""Check the live Studio worker, saved metadata and model trace in a local simulator."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock

from navigation import Episode, trial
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
            choices = {k: v[-1] for k, v in WAREHOUSE_METHODS.items()}
            for overrides in (
                choices,
                choices | dict(prediction="linear", perception="calibrated"),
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
                    for key in ("ego", "cov", "objects", "applied"):
                        assert live[key] == json.loads(json.dumps(headless[key]))
                print(overrides, len(recording["frames"]))
        finally:
            session.episode.close()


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


if __name__ == "__main__":
    check_session()
    check_observations()
    check_scores()

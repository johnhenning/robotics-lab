"""Offline integration regression using the Studio environment and sibling packages."""

import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from navigation import Episode
from policies import available
from robotics_viz.studio import DEFAULTS, Library, Session, encode
from worker import local


def main() -> None:
    with TemporaryDirectory() as folder:
        library = Library(Path(folder))
        session = Session(Episode, library, {"Mac mini": local}, policies=available())
        for policy in ("baseline", "gentle", "pid", "lqr", "mpc"):
            session.reset("crossing", 41, options={**DEFAULTS, "controller": policy})
            while not session.frames[-1]["done"]:
                session.advance()
            frames = session.frames
            outcome = frames[-1]["done"]
            assert outcome == ("timeout" if policy == "gentle" else "goal"), (policy, outcome)
            assert all(f["controller"] == policy and f["tick"] == i for i, f in enumerate(frames))
            assert all(f["nees"] >= 0 and f["clearance"] > 0 for f in frames)
            assert all(f["task"]["stamp_ns"] == f["stamp_ns"] for f in frames)
            assert any(f["risk"] and f["candidate"] and f["occupied"] for f in frames)
            meta = session.command(dict(op="save", generation=session.generation))
            assert library.read(meta["id"])["frames"] == json.loads(encode(frames))
            print(policy, outcome, len(frames))
        session.reset("changed", 41, options={**DEFAULTS, "delay": 3, "dropout": 1})
        assert session.frames[0]["scan"] == []
        for command in ("clear", "east", "center", "spawn", "remove"):
            result = session.command(
                dict(op="intervene", generation=session.generation, command=command)
            )
            assert result["frame"]["intervention"] == command
        assert session.frames[1]["box"] is None and session.frames[2]["applied"] == (0.6, 0)
        assert session.frames[4]["actor"] and not session.frames[5]["actor"]
        # A negotiated local session must also gate manual input and stale commands.
        session.episode.close()
        session = Session(
            Episode,
            library,
            {"Mac mini": local},
            policies=available(),
            supervision=True,
            body_controls=True,
            heading_control=True,
        )
        for delay, reason in ((3, "accepted"), (4, "invalid-age")):
            run = Episode("original", 41, delay=delay)
            try:
                for _ in range(delay + 2):
                    f = run.step()
                assert f["safety"]["reason"] == reason
                assert f["safety"]["age_ns"] == round(delay * 1e9 / 30)
            finally:
                run.close()
        session.reset(
            "changed",
            41,
            options={**DEFAULTS, "dropout": 1, "reasoning": "agent", "safety": "supervised"},
        )
        result = session.command(
            dict(op="intervene", generation=session.generation, command="east")
        )
        frame = result["frame"]
        assert frame["applied"] == (0, 0) and frame["safety"]["reason"] == "invalid-range"
        assert frame["safety"]["request"] == (0.6, 0) and frame["safety"]["source"] == "manual"
        assert frame["agent"]["action"] in ("hold", "relocalize")
        session.reset(
            "changed", 41, options={**DEFAULTS, "reasoning": "agent", "safety": "supervised"}
        )
        while not session.frames[-1]["done"]:
            session.advance()
        assert any(f["agent"]["action"] == "replan" for f in session.frames)
        meta = session.command(dict(op="save", generation=session.generation))
        assert library.read(meta["id"])["frames"] == json.loads(encode(session.frames))
        for body in ("ant", "humanoid", "swimmer"):
            session.reset(body, 41, options=DEFAULTS)
            session.advance()
            assert session.frames[-1]["segments"] and session.frames[-1]["steps"] > 0
        for policy in available():
            session.reset("humanoid", 42, options={**DEFAULTS, "policy": policy})
            session.advance()
            f = session.frames[-1]
            assert f["steps"] == 2 and f["decision"] == policy and f["actor_sha256"]
            # Regression check for normalization, actuator scaling, and both substeps.
            assert math.isclose(f["episode_return"], f["reward"])
            if policy in ("tqc", "tqc-ramp"):
                while not session.frames[-1]["done"]:
                    session.advance()
                f = session.frames[-1]
                assert f["steps"] == 1000 and f["forward_m"] > 40
        assert session.episode
        session.episode.close()


if __name__ == "__main__":
    main()

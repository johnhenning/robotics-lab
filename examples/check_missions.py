"""Run the same simulation workers, plan checks, execution and recording as Studio."""

import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from grasp_vla import demonstrations, train
from instruct import execute, preview, setup
from robotics_viz.studio import Session


def reject(session: Session, text: str) -> None:
    count = len(session.frames)
    try:
        preview(session, text)
    except ValueError:
        assert len(session.frames) == count and not session.running
        return
    raise AssertionError(text)


def check(root: Path) -> None:
    s = setup(root, "grasp", 41, "local", "visual")
    reject(s, "Place it in the left bin")
    reject(s, "Pick up the blue cube and pick up the green cube")
    for text in (
        "Pick up the red cube",
        "Place it in the left bin",
        "Put the blue block in the right bin then go home",
    ):
        result = execute(s, preview(s, text))
        assert result["status"] == "complete", result
    blocks = {b["color"]: b["zone"] for b in s.frames[-1]["grasp"]["blocks"]}
    assert blocks == {"red": "left", "green": "", "blue": "right"}
    meta = s.command(dict(op="save", generation=s.generation))
    data = s.library.read(meta["id"])
    assert data["frames"][-1]["mission"] == result
    s.reset("city", 41)
    result = execute(s, preview(s, "Wait for green then wait for pedestrians to clear then go"))
    assert result["status"] == "complete" and s.frames[-1]["done"] == "goal", result
    s.reset("highway", 41)
    reject(s, "Wait for green")
    reject(s, "Drive one meter then stop")
    start = s.frames[0]["road"]["sensor"]["pose"][0]
    result = execute(s, preview(s, "Stay in this lane and advance 80 meters at 15 m/s then stop"))
    sensor = s.frames[-1]["road"]["sensor"]
    assert result["status"] == "complete" and sensor["speed"] < 0.07
    assert abs(sensor["pose"][0] - start - 80) < 0.12
    s.reset("city", 41, options={"sensing": "lidar-off", "profile": "normal", "traffic": "busy"})
    assert not s.state()["instructions"]
    reject(s, "Go")
    assert s.episode
    s.episode.close()
    # Generate a fresh local model. No network weights or external datasets.
    with patch.dict(os.environ, ROBOLAB_POLICY_DIR=str(root)):
        train(demonstrations(192)).save(root / "table-vla.npz")
        s = setup(root, "grasp", 41, "local", "learned")
        reject(s, "Pick up the blue cube")
        result = execute(s, preview(s, "Put the blue cube in the left bin"))
        assert result["engine"] == "table-vla" and result["status"] == "complete", result
        assert s.frames[-1]["tick"] == 151
        assert any(
            b["color"] == "blue" and b["zone"] == "left" for b in s.frames[-1]["grasp"]["blocks"]
        )
        reject(s, "Put the red block in the right bin")
        assert s.episode
        s.episode.close()


if __name__ == "__main__":
    with TemporaryDirectory() as folder:
        check(Path(folder))
    print("Verified multi-step transfers, replay, sensor-driven missions and Table VLA")

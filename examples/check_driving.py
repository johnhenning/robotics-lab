"""Exercise native traffic, Studio dispatch, the shared clock and full JSON replays."""

from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory

from benchmark_driving import benchmark
from driving import HZ, LIMIT, SCENARIOS, Driving
from navigation import Episode
from robotics_viz.studio import DRIVING, Library, Session
from worker import local


def check_episode(session: Session, mode: str) -> None:
    options = {"profile": "normal", "traffic": "busy"}
    session.reset(mode, 41, "Mac mini", options)
    with closing(Driving(mode, 41, options)) as reference:
        for tick in range(LIMIT + 1):
            if tick:
                session.advance()
            f = session.frames[-1]
            assert f["tick"] == tick and f["t"] == tick / HZ
            assert f["run_id"] == session.run_id
            assert f["clearance"] > 0 and f["backend"] == "cpp"
            for key, value in reference.step().items():
                assert key == "ms" or f[key] == value, (mode, tick, key)
            if f["done"]:
                break
        assert f["done"] == "goal" and f["road"]["ego"]["x"] >= f["road"]["goal_x"]
        try:
            reference.step()
        except RuntimeError:
            pass
        else:
            raise AssertionError("Advanced past the last snapshot")
    frames = session.frames
    actions = {f["decision"] for f in frames}
    first = frames[0]["road"]
    last = frames[-1]["road"]
    assert len(first["actors"]) > 3
    if mode in ("city", "crosswalk"):
        walkers = [a for a in first["actors"] if a["kind"] == "person"]
        assert len(walkers) >= 2 and "yield" in actions
        final_y = {a["id"]: a["y"] for a in last["actors"]}
        assert all(a["y"] * final_y[a["id"]] < 0 for a in walkers)
        if mode == "city":
            assert first["signal"] == "red" and last["signal"] == "green"
            assert any(abs(a["yaw"]) > 1 and a["kind"] == "car" for a in first["actors"])
            assert any(f["decision"] == "stop" and f["road"]["ego"]["speed"] < 0.1 for f in frames)
            assert all(
                f["road"]["ego"]["x"] + f["road"]["ego"]["length"] / 2 <= -8.5
                for f in frames
                if f["road"]["signal"] == "red"
            )
    if mode == "highway":
        assert {"change lane", "pass"} <= actions
        assert abs(last["ego"]["y"]) < 0.1
    if mode == "merge":
        assert "merge" in actions and abs(last["ego"]["y"] + 3.6) < 0.1
    if mode == "braking":
        assert "brake" in actions and min(f["road"]["accel"] for f in frames) < -3.5
    meta = session.command(dict(op="save", generation=session.generation))
    saved = session.library.read(meta["id"])
    assert saved["meta"]["options"] == options and saved["frames"] == frames
    print(mode, len(frames), "frames", sorted(actions), "replayed")


def main() -> None:
    assert SCENARIOS == DRIVING
    with TemporaryDirectory() as tmp:
        session = Session(Episode, Library(Path(tmp)), {"Mac mini": local}, driving=True)
        try:
            for mode in SCENARIOS:
                check_episode(session, mode)
            session.reset("crossing", 41)
            assert "cart" in session.frames[0]
        finally:
            if session.episode:
                session.episode.close()
    matrix = benchmark(list(SCENARIOS), [1, 999999], ["normal", "cautious"], ["standard", "busy"])
    assert len(matrix["runs"]) == 40
    assert all(r["outcome"] == "goal" and r["min_gap_m"] > 0 for r in matrix["runs"])
    assert matrix["timing"]["steps"] == sum(r["ticks"] for r in matrix["runs"])


if __name__ == "__main__":
    main()

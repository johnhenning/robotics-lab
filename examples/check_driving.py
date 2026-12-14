"""Exercise native driving, sensor fusion, Studio dispatch and full JSON replays."""

from contextlib import closing
from math import dist
from pathlib import Path
from tempfile import TemporaryDirectory

from benchmark_driving import benchmark
from driving import HZ, LIMIT, SCENARIOS, Driving
from navigation import Episode
from robotics_viz.studio import ROAD_MODES as DRIVING
from robotics_viz.studio import Library, Record, Session
from worker import local

OPTIONS = {"profile": "normal", "traffic": "busy"}
# Original v20 worker (cecf444), seed 41, OPTIONS. Final tick and longitudinal position in m.
ORACLE = {
    "city": (444, 31.244464),
    "highway": (439, 270.259107),
    "merge": (441, 245.144338),
    "crosswalk": (415, 30.250653),
    "braking": (476, 230.357962),
}


def check_layouts(session: Session) -> None:
    layouts = []
    for seed in range(32):
        session.reset("random", seed, "Mac mini", OPTIONS)
        road = session.frames[0]["road"]
        assert road["mode"] == "random" and road["sensing"] == "fusion"
        layout = road["layout"]
        assert (road["ego"]["x"], road["ego"]["y"]) == (layout["start_x"], layout["start_y"])
        layouts.append(layout)
    assert {m["scenario"] for m in layouts} == set(ORACLE)
    assert {m["junction"] for m in layouts if m["scenario"] == "city"} == {
        "T-north",
        "T-south",
        "four-way",
    }
    assert {m["lanes"] for m in layouts} == {2, 3}
    assert len({m["lane"] for m in layouts}) > 1
    assert len({m["offset"] for m in layouts}) > 1


def check_fusion(frames: list[Record]) -> None:
    roads = [f["road"] for f in frames]
    sensors = [r["sensor"] for r in roads]
    assert all(s["scan"] and s["image"] and s["lidar_hits"] > 0 for s in sensors)
    assert sensors[0]["image"] != sensors[-1]["image"]
    errors = [dist(r["sensor"]["pose"][:2], (r["ego"]["x"], r["ego"]["y"])) for r in roads]
    assert 0 < max(errors) < 0.1  # This synthetic fixture uses a known map of reflectors.
    assert all(s["fixes"] > 0 and 0 < s["sigma"] < 0.1 for s in sensors)
    assert sensors[-1]["sigma"] < sensors[0]["sigma"]
    assert any(s["nis"] > 0 and s["risk"] > 0 for s in sensors)

    tracks = [t for s in sensors for t in s["tracks"]]
    assert any(s["detections"] and s["tracks"] for s in sensors)
    assert all(t["sigma"] > 0 and len(t["future"]) == 3 for t in tracks)
    assert any(dist(t["future"][0], t["future"][2]) > 1 for t in tracks)
    initial = {t["id"] for t in sensors[0]["tracks"]}
    assert any(t["id"] in initial for t in sensors[HZ]["tracks"])
    scenario = roads[0]["layout"]["scenario"]
    if scenario in ("city", "crosswalk"):
        assert any(t["kind"] == "person" for t in tracks)
    if scenario == "city":
        # The light can leave the field of view after the vehicle passes it.
        assert {"red", "green"} <= {s["signal"] for s in sensors}
        assert all(r["sensor"]["signal"] in ("unknown", r["signal"]) for r in roads)
    else:
        assert all(s["signal"] == "none" for s in sensors)


def check_outage(session: Session, sensing: str) -> None:
    session.reset("city", 41, "Mac mini", dict(OPTIONS, sensing=sensing))
    while not session.frames[-1]["done"]:
        session.advance()
    frames = session.frames
    assert len(frames) == LIMIT + 1 and frames[-1]["done"] == "timeout"
    assert frames[0]["road"]["ego"]["speed"] > 0
    assert all(f["road"]["ego"]["speed"] < 0.1 for f in frames[-HZ:])
    for frame in frames:
        road = frame["road"]
        s = road["sensor"]
        assert road["sensing"] == sensing and s["override"] == "sensor outage"
        assert frame["decision"] == "sensor stop" and road["target_speed"] == 0
        assert frame["clearance"] > 0 and not s["detections"] and not s["tracks"]
        if sensing == "camera-off":
            assert not s["image"] and s["signal"] == "unknown" and s["scan"] and s["fixes"]
        else:
            assert s["image"] and s["signal"] == road["signal"]
            assert not s["scan"] and not s["fixes"] and not s["lidar_hits"]
    print(sensing, "stopped through timeout")


def check_episode(session: Session, mode: str, sensing: str = "fusion") -> None:
    options = dict(OPTIONS, sensing=sensing)
    # Compare the default Studio setting to a separately initialized explicit worker.
    session.reset(mode, 41, "Mac mini", OPTIONS if sensing == "fusion" else options)
    assert session.options == options
    frames = session.frames
    layout = frames[0]["road"]["layout"]
    with closing(Driving(mode, 41, options)) as reference:
        for tick in range(LIMIT + 1):
            if tick:
                session.advance()
            f = frames[-1]
            assert f["tick"] == tick and f["t"] == tick / HZ
            assert f["stamp_ns"] == tick * 1_000_000_000 // HZ
            assert f["run_id"] == session.run_id
            assert f["clearance"] > 0 and f["backend"] == "cpp"
            assert f["road"]["layout"] == layout and f["road"]["sensing"] == sensing
            for key, value in reference.step().items():
                assert key == "ms" or f[key] == value, (mode, sensing, tick, key)
            if f["done"]:
                break
        assert frames[-1]["done"] == "goal", (mode, sensing)
        try:
            reference.step()
        except RuntimeError:
            pass
        else:
            raise AssertionError("Advanced past the last snapshot")
    actions = {f["decision"] for f in frames}
    first = frames[0]["road"]
    last = frames[-1]["road"]
    assert last["ego"]["x"] >= last["goal_x"]
    if sensing == "oracle":
        assert all("sensor" not in f["road"] for f in frames)
        final_tick, x = ORACLE[mode]
        assert frames[-1]["tick"] == final_tick and abs(last["ego"]["x"] - x) < 1e-5
    else:
        check_fusion(frames)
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
    assert meta["mode"] == mode and meta["options"] == options and meta["seed"] == 41
    assert session.library.read(meta["id"]) == dict(meta=meta, frames=frames)
    print(mode, sensing, len(frames), "frames", sorted(actions), "replayed")


def main() -> None:
    assert SCENARIOS == DRIVING == (*ORACLE, "random")
    with TemporaryDirectory() as tmp:
        session = Session(
            Episode, Library(Path(tmp)), {"Mac mini": local}, driving=True, road_sensors=True
        )
        try:
            check_layouts(session)
            for mode in SCENARIOS:
                check_episode(session, mode)
            for mode in ORACLE:
                check_episode(session, mode, "oracle")
            for sensing in ("camera-off", "lidar-off"):
                check_outage(session, sensing)
            session.reset("crossing", 41)
            assert "cart" in session.frames[0]
        finally:
            if session.episode:
                session.episode.close()
    matrix = benchmark(list(SCENARIOS), [1, 999999], ["normal", "cautious"], ["standard", "busy"])
    assert matrix["sensing"] == ["fusion"] and len(matrix["runs"]) == 48
    for r in matrix["runs"]:
        assert r["sensing"] == "fusion" and r["outcome"] == "goal" and r["min_gap_m"] > 0, r
        assert r["localization_samples"] == r["ticks"] + 1 and 0 < r["localization_rmse_m"] < 0.1
        assert 0 < r["forecast_1s_matches"] <= min(r["forecast_1s_actors"], r["forecast_1s_tracks"])
        assert r["forecast_1s_fde_m"] > 0
    assert matrix["timing"]["steps"] == sum(r["ticks"] for r in matrix["runs"])
    print("48 fusion trials reached the goal with positive clearance")


if __name__ == "__main__":
    main()

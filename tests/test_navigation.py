from robotics_lab.navigation import Object, Planner, limit


def test_path_and_memory() -> None:
    plan = Planner()
    goal = (9.0, 0.0)
    obstacle = Object(1, (6.0, 0.0), ((6.0, 0.0),), False)
    assert plan.plan((1.0, 0.0), goal, [obstacle], 0.1).decision == "continue"
    assert plan.plan((3.0, 0.0), goal, [], 0.1).waypoint[1] > 1
    assert plan.plan((6.0, 1.4), goal, [], 0.1).decision == "detour"
    assert plan.plan((8.0, 1.4), goal, [], 0.1).waypoint == goal
    assert plan.plan(goal, goal, [], 0.1).decision == "arrived"
    assert limit(3, 4, 1) == (0.6, 0.8)


def test_forecast_changes_command() -> None:
    forecast = Object(9, (3.0, -1.3), ((3.0, -0.2),), True)
    plan = Planner()
    assert plan.plan((2.0, 0.0), (9.0, 0.0), [], 0.1).decision == "continue"
    wait = plan.plan((2.0, 0.0), (9.0, 0.0), [forecast], 0.1)
    assert wait.decision == "yield" and wait.hazard == 9
    assert plan.box is None


def test_pass_memory_tracks_the_far_face_in_both_directions() -> None:
    for sign in (-1, 1):
        plan = Planner(pass_memory=True)
        goal = (sign * 6.0, 0.0)
        first = Object(1, (0.0, 0.0), ((0.0, 0.0),), False)
        shifted = Object(2, (0.4 * sign, 0.0), ((0.4 * sign, 0.0),), False)
        assert plan.plan((1.3 * sign, 1.3), goal, [first], 0.1).decision == "detour"
        assert plan.plan((1.55 * sign, 1.3), goal, [], 0.1).decision == "continue"
        pose = (1.6 * sign, 1.3)
        assert plan.plan(pose, goal, [shifted], 0.1).decision == "continue"
        assert plan.box == shifted.xy
        moving = Object(9, (2.0 * sign, 1.2), (), True)
        assert plan.plan(pose, goal, [moving], 0.1).decision == "yield"
        assert plan.plan((1.39 * sign, 1.3), goal, [], 0.1).decision == "detour"


def test_pass_memory_resets_and_default_keeps_original_decisions() -> None:
    goal = (6.0, 0.0)
    box = Object(1, (0.0, 0.0), ((0.0, 0.0),), False)
    for enabled in (True, False):
        plan = Planner(pass_memory=enabled)
        assert plan.plan((1.6, 1.4), goal, [box], 0.1).decision == "continue"
        expected = "continue" if enabled else "detour"
        assert plan.plan((1.2, 1.4), goal, [], 0.1).decision == expected
        assert plan.plan((1.2, 1.4), (-6.0, 0.0), [], 0.1).decision == "detour"
        assert plan.plan((1.2, 1.4), goal, [], 0.1).decision == "detour"
        plan.plan((1.6, 1.4), goal, [], 0.25)
        assert plan.plan((1.2, 1.4), goal, [], 0.1).decision == "detour"


def test_pass_memory_keeps_lateral_offset_until_clear() -> None:
    box = Object(1, (0.0, 0.0), ((0.0, 0.0),), False)
    for sign in (-1, 1):
        goal = (6.0 * sign, 0.0)
        pose = (1.45 * sign, 1.3)
        baseline = Planner().plan(pose, goal, [box], 0.1)
        lane = Planner(pass_memory=True).plan(pose, goal, [box], 0.1)
        assert baseline.waypoint[0] == sign * 1.58
        assert lane.waypoint == (goal[0], baseline.waypoint[1])
        assert lane.decision == "detour"

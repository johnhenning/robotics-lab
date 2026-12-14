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

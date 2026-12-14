"""Count planner requests before downstream controller overrides."""

from collections import Counter

from navigation import Episode

from robotics_lab.navigation import Object, Planner, Route


class AuditPlanner(Planner):
    def __init__(self) -> None:
        super().__init__(pass_memory=True)
        self.requests: Counter[str] = Counter()

    def plan(
        self,
        xy: tuple[float, float],
        goal: tuple[float, float],
        objects: list[Object],
        margin: float,
    ) -> Route:
        route = super().plan(xy, goal, objects, margin)
        self.requests[route.decision] += 1
        return route


def main() -> None:
    episode = Episode("crossing", 925, obstacle="seeded", backend="python")
    try:
        planner = AuditPlanner()
        episode.agent.planner = planner
        episode.agent.guidance = "interactive"
        while True:
            frame = episode.step()
            if frame["done"]:
                break
        print(frame["done"], planner.requests)
        assert sum(planner.requests.values()) == frame["tick"] + 1
    finally:
        episode.close()


if __name__ == "__main__":
    main()

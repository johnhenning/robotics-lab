"""Local route decisions for a fixed-heading planar cart, using estimates only."""

from dataclasses import dataclass
from math import dist, hypot


@dataclass(frozen=True)
class Object:
    identity: int
    xy: tuple[float, float]
    future: tuple[tuple[float, float], ...]
    moving: bool


@dataclass(frozen=True)
class Route:
    decision: str
    waypoint: tuple[float, float]
    hazard: int | None = None


class Planner:
    """Keep a stationary obstruction in memory while passing it."""

    def __init__(self, *, pass_memory: bool = False) -> None:
        self.pass_memory = pass_memory
        self._passed_direction: int | None = None
        self.box: tuple[float, float] | None = None
        self.side = 1

    def plan(
        self,
        xy: tuple[float, float],
        goal: tuple[float, float],
        objects: list[Object],
        margin: float,
    ) -> Route:
        x, y = xy
        if dist(xy, goal) < 0.13:
            return Route("arrived", xy)
        direction = 1 if goal[0] >= x else -1
        for ob in objects:
            if not ob.moving and ob.future and abs(ob.xy[1]) < 0.9:
                if self.box is None or dist(self.box, ob.xy) < 1.3:
                    if self.box is None:
                        self.side = 1 if y >= ob.xy[1] - 0.25 else -1
                    self.box = ob.xy
        wp = goal
        decision = "continue"
        if self.box:
            bx, by = self.box
            ahead = (bx - x) * direction
            # Seeing the far face can shift the estimated center after passing.
            # Only suppress detour re-entry. Moving tracks still get checked below.
            if self.pass_memory:
                if self._passed_direction != direction or ahead > -1.0 or margin >= 0.2:
                    self._passed_direction = None
                if ahead <= -1.55 and margin < 0.2:
                    self._passed_direction = direction
            if (
                self._passed_direction is None
                and -1.55 < ahead < 3.8
                and (goal[0] - bx) * direction > -1.25
            ):
                side_y = max(-1.95, min(1.95, by + self.side * (1.23 + margin)))
                near = bx - direction * 1.42
                target = near if (near - x) * direction > 0.15 else bx + direction * 1.58
                # Once alongside, track the exit lane without braking for an
                # intermediate point just 3 cm past the release threshold.
                if self.pass_memory and ahead <= 0 and (goal[0] - target) * direction > 0:
                    target = goal[0]
                wp = (target, side_y)
                decision = "detour"
        length = max(1e-5, dist(xy, wp))
        ux, uy = (wp[0] - x) / length, (wp[1] - y) / length
        for ob in objects:
            if not ob.moving and ob.future:
                continue
            for px, py in (ob.xy, *ob.future):
                forward = (px - x) * ux + (py - y) * uy
                lateral = abs((px - x) * uy - (py - y) * ux)
                if -0.1 < forward < min(1.55, length + 0.4) and lateral < 0.67 + margin:
                    return Route("yield", xy, ob.identity)
        return Route(decision, wp)


def limit(vx: float, vy: float, maximum: float = 1.05) -> tuple[float, float]:
    scale = max(1.0, hypot(vx, vy) / maximum)
    return vx / scale, vy / scale

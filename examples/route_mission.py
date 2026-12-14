"""Run validated instruction previews through the existing simulation controllers."""

from math import dist, hypot
from typing import TYPE_CHECKING, Any, cast

if TYPE_CHECKING:
    from driving import Driving
    from navigation import Episode

type Record = dict[str, Any]
LANES = {"north": 1.4, "center": 0.0, "south": -1.4}
MOTION = ("advance", "go")


def _x(frame: Record, car: bool) -> float:
    return frame["road"]["sensor"]["pose"][0] if car else frame["ego"][0]


def validate_route(frame: Record, domain: str, steps: list[Record]) -> None:
    """Check scene preconditions for steps already validated by instructions.plan."""
    if not steps or frame.get("done") or domain not in ("car", "cart"):
        raise ValueError("Choose an active car or cart simulation")
    car = domain == "car"
    junction, signal, minimum = "", False, 0.0
    if car:
        road = frame.get("road", {})
        if road.get("sensing") != "fusion" or not road.get("sensor"):
            raise ValueError("Driving instructions require sensor fusion")
        junction = road["layout"]["junction"]
        signal = junction in ("four-way", "T-north", "T-south")
        goal = road["goal_x"]
        # A previously issued control interval precedes the first new plan.
        speed = road["sensor"]["speed"]
        minimum = speed / 30 + speed**2 / 12
    else:
        if frame.get("safety", {}).get("mode") != "supervised" or "ego" not in frame:
            raise ValueError("Choose a supervised warehouse cart")
        goal = frame["goal"][0]
    x = _x(frame, car)
    for i, step in enumerate(steps):
        action = step["action"]
        if action == "green":
            if not car or not signal:
                raise ValueError("This route has no traffic light")
        elif action == "clear":
            if not car or not (signal or junction == "crosswalk"):
                raise ValueError("Choose a pedestrian crossing or city intersection")
        elif action == "advance":
            if car and i == 0 and step["value"] < minimum:
                raise ValueError(
                    "Too close to stop at the current speed. Stop first or go farther."
                )
            x += step["value"]
            if x >= goal - (0.1 if car else 0.13):
                raise ValueError("That distance reaches the end of the route. Use finish instead.")
        elif action not in ("stop", "wait", "go"):
            raise ValueError("Unsupported route action")
        if i == 0 and action in ("wait", "green", "clear"):
            x += minimum
        if step["lane"] not in (("auto", "keep") if car else ("auto", *LANES)):
            raise ValueError("Choose a lane supported by this vehicle")


def _occupied(road: Record) -> bool:
    # Vehicles drive on the two lanes spanning ±lane width. Include a buffer,
    # track uncertainty and the first half-second forecast for incoming walkers.
    half = road["layout"]["lane"]
    for track in road["sensor"]["tracks"]:
        if track["kind"] == "person":
            margin = half + 0.45 + 2 * track["sigma"]
            if abs(track["y"]) <= margin or abs(track["future"][0][1]) <= margin:
                return True
    return False


class RouteMission:
    """Run one server-owned plan. All timing uses the simulation clock."""

    def __init__(self, episode: Driving | Episode, frame: Record, preview: Record) -> None:
        validate_route(frame, preview["domain"], preview["steps"])
        self.engine = preview["engine"]
        self.car = preview["domain"] == "car"
        self.steps = [s.copy() for s in preview["steps"]]
        self.index = 0
        self.target: float | None = None
        self.since: float | None = None
        self.first = True
        self.braking = False
        self.closed = False
        if self.car:
            self.driver = cast("Driving", episode)
        else:
            self.cart = cast("Episode", episode)
            self.goal = self.cart.agent.goal
            self.cap = self.cart.agent.speed_cap
            self.previous = frame["ego"]

    def before(self, frame: Record) -> None:
        if self.closed:
            raise RuntimeError("Route instruction has ended")
        step = self.steps[self.index]
        action = step["action"]
        if self.first and action == "advance":
            self.target = _x(frame, self.car) + step["value"]
        if self.car:
            self.driver.constrain(
                hold=action not in MOTION,
                speed=step["speed"],
                stop_x=self.target,
                keep_lane=step["lane"] == "keep",
            )
        else:
            self.previous = frame["ego"]
            self._cart(step, frame)
        self.first = False

    def _cart(self, step: Record, frame: Record) -> None:
        # Arriving at a temporary goal terminates the warehouse episode. Track
        # advance distance along the route instead and slow before the mark.
        agent = self.cart.agent
        agent.goal = self.goal[0], LANES.get(step["lane"], self.goal[1])
        agent.speed_cap = min(self.cap, step["speed"] or self.cap)
        if self.target is not None:
            remaining = self.target - frame["ego"][0]
            agent.speed_cap = min(agent.speed_cap, max(0.2, 4 * remaining))
            self.braking |= remaining <= 0.035
        # Discard queued commands at step changes through the regular supervised gate.
        if self.first or self.braking or step["action"] not in MOTION:
            self.cart.intervene("stop")

    def _stationary(self, frame: Record) -> bool:
        if self.car:
            return frame["road"]["sensor"]["speed"] <= 0.06
        # A zero command alone does not establish that the servo has settled.
        return hypot(*frame["applied"]) == 0 and dist(self.previous, frame["ego"]) < 0.005

    def _progress(self, frame: Record, step: Record) -> tuple[str, str]:
        action = step["action"]
        if frame["done"]:
            if action == "go" and frame["done"] == "goal":
                return "complete", "Route goal reached"
            return "failed", "Episode ended before the step finished · " + frame["done"]
        if action == "go":
            return "running", "Following the route to the goal"
        if self.target is not None:
            left = self.target - _x(frame, self.car)
            if left > 0.12 or (not self.car and not self.braking):
                self.since = None
                return "running", f"{left:.2f} m remaining along X"
            if left < -0.12:
                return "failed", "Passed the requested stopping point"
        if not self._stationary(frame):
            self.since = None
            return "running", "Waiting to come to rest"
        if action == "green" and frame["road"]["sensor"]["signal"] != "green":
            self.since = None
            return "running", "Waiting for a green camera signal"
        if action == "clear" and _occupied(frame["road"]):
            self.since = None
            return "running", "Waiting for pedestrian tracks to clear"
        if self.since is None:
            self.since = frame["t"]
        # Confirm a quiet crossing over several frames to bridge brief dropouts.
        duration = step["value"] if action == "wait" else 0.5 if action == "clear" else 0.1
        remaining = duration - (frame["t"] - self.since)
        if remaining > 1e-9:
            return "running", f"Holding position for {remaining:.2f} s"
        if action == "advance":
            return "complete", "Stopped within 12 cm of the estimated X target"
        if action == "green":
            return "complete", "Green signal observed"
        if action == "clear":
            return "complete", "No pedestrian tracks in the crossing buffer for 0.5 s"
        return "complete", "Wait finished" if action == "wait" else "Vehicle stopped"

    def after(self, frame: Record) -> Record:
        index = self.index
        status, reason = self._progress(frame, self.steps[index])
        if status == "complete" and index + 1 < len(self.steps):
            status = "running"
            self.index += 1
            self.since = self.target = None
            self.first = True
            self.braking = False
        elif status != "running":
            self.cancel()
        return dict(
            status=status,
            index=index,
            steps=[s["label"] for s in self.steps],
            reason=reason,
            engine=self.engine,
        )

    def cancel(self) -> None:
        if self.closed:
            return
        self.closed = True
        if self.car:
            # Driving.step releases its native runner on terminal frames.
            if getattr(self.driver, "native", True) is not None:
                self.driver.constrain()
        else:
            self.cart.agent.goal = self.goal
            self.cart.agent.speed_cap = self.cap
            self.cart.intervene("stop")

"""Select independent warehouse dependencies for one simulation episode."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import numpy as np
from control_lab import PID, lqr, mpc, proportional
from perception_lab import Segmenter
from prediction_lab import Forecast, predict
from robotics_belief import Gaussian, nis
from robotics_sim.crossing import LENGTH, START, WALL

from robotics_lab.navigation import Planner, limit

if TYPE_CHECKING:
    from control_lab.native import PlanarController
    from motion_planning_lab.native import RoutePlanner
    from perception_lab import OccupancyGrid, ScanTracker
    from perception_lab.native import OccupancyGrid as NativeGrid
    from perception_lab.native import ScanTracker as NativeTracker
    from prediction_lab.native import Forecaster
    from robotics_belief.native import PlanarFilter

type Point = tuple[float, float]


class PythonBelief:
    """Original sequential scan registration and Gaussian updates."""

    def __init__(self, initial: Point, methods: dict[str, str]) -> None:
        self.methods = methods
        self.pose = Gaussian(initial, np.eye(2) * 0.12**2, 0)

    def step(self, ns: int, delta: np.ndarray, scan: np.ndarray) -> dict[str, Any]:
        scores = []
        if ns:
            self.pose = self.pose.predict(delta, np.eye(2) * 0.0015**2, ns)
        # Robust axis-aligned scan registration against the prior rectangular walls.
        # Foreground returns and absent walls contribute no absolute pose fixes.
        for axis, limits in enumerate(((0, LENGTH), (-WALL, WALL))):
            samples = scan[:, axis]
            offsets = np.concatenate([wall - samples for wall in limits])
            good = offsets[np.abs(offsets - self.pose.mean[axis]) < 0.23]
            if len(good) >= 12:
                if self.methods["estimation"] == "trimmed-mean":
                    trim = len(good) // 5
                    location = np.mean(np.sort(good)[trim:-trim])
                else:
                    location = np.median(good)
                projection = np.eye(2)[axis : axis + 1]
                fix = Gaussian([location], [[0.01**2]], ns)
                scores.append(float(nis(self.pose, fix, projection)))
                if self.methods["belief"] == "robust":
                    # Cauchy weight on the normalized residual, scale 2.5 standard deviations.
                    inflation = 1 + scores[-1] / 2.5**2
                    fix = Gaussian(fix.mean, fix.cov * inflation, ns)
                self.pose = self.pose.condition(fix, projection)
        margin = 2 * float(np.sqrt(np.trace(self.pose.cov)))
        return dict(
            mean=self.pose.mean.tolist(),
            cov=self.pose.cov.tolist(),
            fixes=len(scores),
            nis=scores,
            planner_margin=margin,
            localized=margin < 0.2,
        )


class PythonControl:
    def __init__(self, method: str, hz: float) -> None:
        self.controller = method
        self.hz = hz
        self.pid = [PID(2.8, 0.06, 0.025, 2.0) for _ in range(2)]

    def velocity(self, axis: int, value: float, target: float) -> float:
        error = target - value
        if self.controller == "pid":
            return self.pid[axis].step(error, 1 / self.hz)
        if self.controller == "lqr":
            return lqr(error, 1 / self.hz, 2.0)
        if self.controller == "mpc":
            return mpc(value, [target] * 12, 1 / self.hz, 2.0)
        return proportional(error, 1.2 if self.controller == "gentle" else 2.8, 2.0)

    def step(self, position: Point, target: Point, speed_cap: float) -> Point:
        return limit(
            self.velocity(0, position[0], target[0]),
            self.velocity(1, position[1], target[1]),
            speed_cap,
        )

    def reset(self) -> None:
        for pid in self.pid:
            pid.reset()


class PythonForecast:
    def __init__(self, method: str) -> None:
        self.method = method

    def predict(
        self, history: list[tuple[int, Point]], horizons: tuple[float, ...]
    ) -> tuple[Forecast, ...]:
        return predict(
            history,
            horizons,
            adaptive=self.method == "adaptive",
            acceleration_sigma_mps2=0.0 if self.method == "linear" else 1.5,
        )


@dataclass(frozen=True)
class Components:
    """A fresh set of stateful collaborators, never shared between episodes."""

    belief: PythonBelief | PlanarFilter
    tracker: ScanTracker | NativeTracker
    grid: OccupancyGrid | NativeGrid
    forecast: PythonForecast | Forecaster
    planner: Planner | RoutePlanner
    controller: Callable[[str, float], PythonControl | PlanarController]


def assemble(methods: dict[str, str], segmenter: Segmenter) -> Components:
    initial = (START[0] + 0.085, -0.07)
    if methods["backend"] == "cpp":
        try:
            from control_lab.native import PlanarController
            from motion_planning_lab.native import RoutePlanner
            from perception_lab.native import OccupancyGrid, ScanTracker
            from prediction_lab.native import Forecaster
            from robotics_belief.native import PlanarFilter
        except ImportError as error:
            raise RuntimeError(
                "Build the C++20 warehouse packages or select the Python backend"
            ) from error
        return Components(
            PlanarFilter(initial, 0.12**2, LENGTH, WALL, methods["estimation"], methods["belief"]),
            ScanTracker(segmenter=segmenter),
            OccupancyGrid(),
            Forecaster(methods["prediction"]),
            RoutePlanner(pass_memory=methods["planning"] == "pass-memory"),
            PlanarController,
        )
    if methods["backend"] != "python":
        raise ValueError("Unknown warehouse backend")
    from perception_lab import OccupancyGrid, ScanTracker

    return Components(
        PythonBelief(initial, methods),
        ScanTracker(segmenter=segmenter),
        OccupancyGrid(),
        PythonForecast(methods["prediction"]),
        Planner(pass_memory=methods["planning"] == "pass-memory"),
        PythonControl,
    )

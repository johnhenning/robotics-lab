"""Rig a native road experiment and timestamp the snapshots for Studio."""

from base64 import b64encode
from time import perf_counter_ns
from typing import Any

SCENARIOS = ("city", "highway", "merge", "crosswalk", "braking", "random")
SENSING = ("fusion", "camera-off", "lidar-off", "oracle")
PROFILES = ("normal", "cautious")
DENSITIES = ("standard", "busy")
HZ = 30
LIMIT = 590


class Driving:
    """A synthetic, closed-loop traffic episode. No hardware or network access."""

    def __init__(self, mode: str, seed: int, options: dict[str, Any]) -> None:
        from robolab_bodies import Driving as Native

        options = {"sensing": "fusion", **options}
        if mode not in SCENARIOS or type(seed) is not int or not 0 <= seed <= 999999:
            raise ValueError("Unknown road scenario or invalid seed")
        if (
            options.keys() != {"profile", "traffic", "sensing"}
            or options["sensing"] not in SENSING
            or options["profile"] not in PROFILES
            or options["traffic"] not in DENSITIES
        ):
            raise ValueError("Choose a driving profile and traffic density")
        self.config = {"mode": mode, "profile": options["profile"], "traffic": options["traffic"]}
        self.native = Native(mode, seed, options["profile"], options["traffic"], options["sensing"])

    def constrain(
        self,
        *,
        hold: bool = False,
        speed: float = 0.0,
        stop_x: float | None = None,
        keep_lane: bool = False,
    ) -> None:
        """Replace restrictions on the next native plan. No arguments clears them.

        Hold requests immediate braking. Speed caps the target in m/s (1–25, or
        0 for no cap). The stop uses estimated vehicle centre x in world metres.
        Braking is limited to 6 m/s². Late requests can overshoot and the vehicle
        cannot reverse. Keeping the lane only inhibits starting a new pass.
        """
        if self.native is None:
            raise RuntimeError("Driving episode ended")
        self.native.constrain(hold=hold, speed=speed, stop_x=stop_x, keep_lane=keep_lane)

    def step(self) -> dict[str, Any]:
        begin = perf_counter_ns()
        if self.native is None:
            raise RuntimeError("Driving episode ended")
        frame = self.native.step()
        frame["road"].update(self.config)
        if sensor := frame["road"].get("sensor"):
            sensor["image"] = b64encode(sensor["image"]).decode("ascii")
        frame.update(
            t=frame["tick"] / HZ,
            dt=1 / HZ,
            limit=LIMIT,
            backend="cpp",
            done=frame["done"] or None,
        )
        if frame["done"]:
            self.close()
        frame["ms"] = (perf_counter_ns() - begin) / 1e6
        return frame

    def close(self) -> None:
        self.native = None

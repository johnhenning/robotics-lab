"""Rig a native road experiment and timestamp the snapshots for Studio."""

from time import perf_counter_ns
from typing import Any

SCENARIOS = ("city", "highway", "merge", "crosswalk", "braking")
PROFILES = ("normal", "cautious")
DENSITIES = ("standard", "busy")
HZ = 30
LIMIT = 590


class Driving:
    """A synthetic, closed-loop traffic episode. No hardware or network access."""

    def __init__(self, mode: str, seed: int, options: dict[str, Any]) -> None:
        from robolab_bodies import Driving as Native

        if mode not in SCENARIOS or type(seed) is not int or not 0 <= seed <= 999999:
            raise ValueError("Unknown road scenario or invalid seed")
        if (
            options.keys() != {"profile", "traffic"}
            or options["profile"] not in PROFILES
            or options["traffic"] not in DENSITIES
        ):
            raise ValueError("Choose a driving profile and traffic density")
        self.config = {"mode": mode, **options}
        self.native = Native(mode, seed, options["profile"], options["traffic"])

    def step(self) -> dict[str, Any]:
        begin = perf_counter_ns()
        if self.native is None:
            raise RuntimeError("Driving episode ended")
        frame = self.native.step()
        frame["road"].update(self.config)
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

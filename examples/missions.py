"""Ground bounded, reviewed requests in the live simulation. Never controls hardware."""

from __future__ import annotations

import os
from collections import deque
from pathlib import Path
from typing import Any, cast

from driving import Driving
from grasp import Grasp
from grasp_vla import Policy, instruction
from navigation import Episode
from reasoning_lab.instructions import apple_available, plan
from route_mission import RouteMission, validate_route

type Record = dict[str, Any]


def weights() -> Path:
    return (
        Path(os.environ.get("ROBOLAB_POLICY_DIR", Path(__file__).resolve().parents[1] / "data"))
        / "table-vla.npz"
    )


class Table(Grasp):
    """Choose between a feedback controller and direct learned actuator targets."""

    def __init__(self, seed: int, method: str) -> None:
        if method not in ("visual", "learned"):
            raise ValueError("Unknown tabletop method")
        self.network = Policy.load(weights()) if method == "learned" else None
        self.chunk: deque[list[float]] = deque()
        super().__init__(seed)

    def predict(self, frame: Record, color: str, side: str) -> None:
        assert self.network is not None
        targets = self.network(self.image, frame["grasp"]["state"], instruction(color, side))
        self.chunk.extend(targets.tolist())

    def step(self) -> Record:
        frame = self.step_action(self.chunk.popleft()) if self.chunk else super().step()
        frame["grasp"]["method"] = "learned" if self.network else "visual"
        return frame

    def cancel(self) -> None:
        self.chunk.clear()
        super().cancel()


class Service:
    def __init__(self, *, probe: bool = True) -> None:
        self.engines: tuple[str, ...] = (
            ("local", "apple") if probe and apple_available() else ("local",)
        )
        self.learned = weights().is_file()
        worker = os.environ.get("ROBOLAB_VLA_WORKER")
        self.jobs = None
        if worker:
            from vla_jobs import Jobs

            self.jobs = Jobs(Path(worker).resolve())

    def plan(self, text: str, domain: str, engine: str, frame: Record) -> list[Record]:
        steps = plan(text, domain, engine)
        if domain != "grasp":
            validate_route(frame, domain, steps)
            return steps
        g = frame["grasp"]
        if g["method"] == "learned":
            if frame["tick"] or [s["action"] for s in steps] != ["pick", "place"]:
                raise ValueError("Reset the tabletop and request one block transfer for Table VLA")
            if engine != "local":
                raise ValueError("Use the local instruction check with Table VLA")
        holding = g["holding"]
        colors = {d["color"] for d in g["camera"]["detections"]}
        for step in steps:
            if step["action"] == "pick":
                if holding:
                    raise ValueError("Place the held block before picking another")
                holding = step["color"]
                if holding not in colors:
                    raise ValueError("Requested block is not visible")
            elif step["action"] == "place":
                if not holding:
                    raise ValueError("Pick a block before placing it")
                holding = ""
        return steps

    def start(self, episode: object, frame: Record, preview: Record) -> TableMission | RouteMission:
        if preview["domain"] != "grasp":
            return RouteMission(cast(Driving | Episode, episode), frame, preview)
        return TableMission(cast(Table, episode), preview)


class TableMission:
    def __init__(self, episode: Table, preview: Record) -> None:
        self.table = episode
        self.steps = preview["steps"]
        self.labels = [s["label"] for s in self.steps]
        self.engine = "table-vla" if episode.network else preview["engine"]
        self.index = 0
        self.since: float | None = None
        self.lifted = False

    def before(self, frame: Record) -> None:
        if self.since is not None:
            return
        self.since = frame["t"]
        step = self.steps[self.index]
        if self.table.network:
            self.table.predict(frame, step["color"], self.steps[1]["destination"])
        elif step["action"] in ("pick", "place", "home"):
            self.table.command(step["action"], step["color"], step["destination"])
        else:
            self.table.cancel()

    def _direct(self, g: Record) -> tuple[str, str]:
        color = self.steps[0]["color"]
        dest = self.steps[1]["destination"]
        self.lifted |= g["contacts"] == [color, color] and g["state"][2] > 0.11
        self.index = int(self.lifted)
        if self.table.chunk:
            return "running", f"Table VLA · {len(self.table.chunk)} joint targets remaining"
        zone = next(z for z in g["zones"] if z["name"] == dest)
        visible = any(
            d["color"] == color
            and abs(d["x"] - zone["x"]) <= zone["w"] / 2 - 0.025
            and abs(d["y"] - zone["y"]) <= zone["h"] / 2 - 0.025
            for d in g["camera"]["detections"]
        )
        if self.lifted and visible and not any(g["contacts"]):
            return "complete", f"Confirmed lift and release of {color} in the {dest} bin"
        return "failed", "Could not verify lift and release in the requested bin"

    def after(self, frame: Record) -> Record:
        g = frame["grasp"]
        step = self.steps[self.index]
        if self.table.network:
            status, reason = self._direct(g)
            g.update(status=status, phase="direct")
        else:
            status, reason = g["status"], g["error"] or g["phase"].capitalize()
            if step["action"] in ("stop", "wait") and status != "failed":
                assert self.since is not None
                left = step["value"] - (frame["t"] - self.since)
                status = "running" if left > 1e-7 else "complete"
                reason = f"Holding · {max(0.0, left):.1f} s left"
        i = self.index
        if status == "complete" and self.index + 1 < len(self.steps):
            self.index += 1
            self.since = None
            status = "running"
        if frame["done"] and status != "complete":
            status, reason = "failed", "Episode time limit"
        return dict(engine=self.engine, steps=self.labels, index=i, status=status, reason=reason)

    def cancel(self) -> None:
        self.table.cancel()

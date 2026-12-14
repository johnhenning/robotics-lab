"""Headless SCARA table. Only the simulator and the scoring view see block poses.

The idealized, calibrated overhead sensor sees colored blocks and the table,
without arm occlusion. Its orthographic image is the only object-position
input to the controller. MuJoCo integrates every joint and free cube, including
the two contact pads. There are no attachments, welds or scripted object poses.
"""

from base64 import b64encode
from collections.abc import Callable, Sequence
from math import acos, atan2, dist, hypot, isfinite
from random import Random
from struct import pack
from time import perf_counter_ns
from typing import Any
from zlib import compress, crc32

import numpy as np

# MuJoCo re-exports these symbols from its compiled Python extensions.
from mujoco import MjData, MjModel, mj_forward, mj_step  # pyrefly: ignore[missing-module-attribute]

HZ, LIMIT, SUBSTEPS = 30, 590, 16
WIDTH, HEIGHT, SCALE = 96, 64, 0.01
BASE, LINK = 0.29, 0.36
HIGH, LOW, OPEN, CLOSED = 0.135, 0.029, 0.044, 0.020
COLORS = {"red": (225, 65, 72), "blue": (56, 115, 235), "green": (44, 186, 111)}
ZONES = {"left": -0.34, "right": 0.34}
Policy = Callable[[bytes, str], tuple[float, float]]
Record = dict[str, Any]


def _model(seed: int) -> MjModel:
    rng = Random(seed)
    slots = [-0.16, 0.0, 0.16]
    rng.shuffle(slots)
    cubes = ""
    for color, rgb in COLORS.items():
        x = slots.pop() + rng.uniform(-0.025, 0.025)
        y = rng.uniform(-0.165, 0.075)
        rgba = " ".join(str(value / 255) for value in rgb)
        cubes += f"""
        <body name="{color}" pos="{x} {y} .025">
          <freejoint/>
          <geom name="{color}" size=".025 .025 .025" mass=".09" rgba="{rgba} 1"/>
        </body>"""
    return MjModel.from_xml_string(f"""
    <mujoco>
      <option timestep="{1 / (HZ * SUBSTEPS)}" integrator="implicitfast"
              cone="elliptic" impratio="10"/>
      <default>
        <geom type="box" solref=".006 1" solimp=".95 .99 .001"/>
        <default class="arm">
          <geom contype="0" conaffinity="0" mass=".2"/>
          <joint armature=".01"/>
        </default>
      </default>
      <worldbody>
        <geom name="table" pos="0 0 -.025" size=".48 .32 .025"/>
        <body name="shoulder" pos="0 {BASE} .24" childclass="arm">
          <joint name="shoulder" axis="0 0 1"/>
          <geom pos="{LINK / 2} 0 0" size="{LINK / 2} .026 .019"/>
          <body name="elbow" pos="{LINK} 0 0">
            <joint name="elbow" axis="0 0 1"/>
            <geom pos="{LINK / 2} 0 0" size="{LINK / 2} .023 .016"/>
            <body name="palm" pos="{LINK} 0 -.24" gravcomp="1">
              <joint name="z" type="slide" axis="0 0 1"/>
              <joint name="yaw" axis="0 0 1"/>
              <geom pos="0 0 .065" size=".066 .025 .015"/>
              <body name="left" pos="-.007 0 0" gravcomp="1">
                <joint name="left" type="slide" axis="-1 0 0"/>
                <geom class="main" name="left" size=".007 .028 .025" mass=".04"
                      condim="4" friction="2 .01 .001"/>
              </body>
              <body name="right" pos=".007 0 0" gravcomp="1">
                <joint name="right" type="slide" axis="1 0 0"/>
                <geom class="main" name="right" size=".007 .028 .025" mass=".04"
                      condim="4" friction="2 .01 .001"/>
              </body>
            </body>
          </body>
        </body>
        {cubes}
      </worldbody>
      <actuator>
        <position joint="shoulder" kp="850" kv="16"/>
        <position joint="elbow" kp="750" kv="11"/>
        <position joint="z" kp="3000" kv="52"/>
        <position joint="yaw" kp="100" kv="2"/>
        <position joint="left" kp="1650" kv="15"/>
        <position joint="right" kp="1650" kv="15"/>
      </actuator>
    </mujoco>""")


def _chunk(tag: bytes, body: bytes) -> bytes:
    return pack(">I", len(body)) + tag + body + pack(">I", crc32(tag + body))


def _png(rgb: bytes) -> str:
    header = pack(">IIBBBBB", WIDTH, HEIGHT, 8, 2, 0, 0, 0)
    stride = WIDTH * 3
    rows = b"".join(b"\0" + rgb[i : i + stride] for i in range(0, len(rgb), stride))
    image = b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", header)
    return b64encode(image + _chunk(b"IDAT", compress(rows, 1)) + _chunk(b"IEND", b"")).decode()


def _project(data: MjData) -> bytes:
    """Rasterize top faces with pixel centers on a 1 cm grid."""
    image = np.full((HEIGHT, WIDTH, 3), (35, 46, 61), np.uint8)
    image[14:50, 6:22] = image[14:50, 74:90] = (61, 78, 92)
    for color, rgb in COLORS.items():
        body = data.body(color)
        x, y = body.xpos[:2]
        c, s = body.xmat[0], body.xmat[3]
        cx = WIDTH / 2 + x / SCALE
        cy = HEIGHT / 2 - y / SCALE
        left, right = max(0, int(cx) - 4), min(WIDTH, int(cx) + 5)
        top, bottom = max(0, int(cy) - 4), min(HEIGHT, int(cy) + 5)
        dx = np.arange(left, right) + 0.5 - cx
        dy = cy - np.arange(top, bottom)[:, None] - 0.5
        mask = (abs(c * dx + s * dy) < 2.5) & (abs(c * dy - s * dx) < 2.5)
        image[top:bottom, left:right][mask] = rgb
    return image.tobytes()


def detect(image: bytes) -> list[Record]:
    """Segment dominant RGB channels, then invert the camera calibration."""
    pixels = np.frombuffer(image, np.uint8).reshape(HEIGHT, WIDTH, 3)
    result = []
    for i, name in enumerate(("red", "green", "blue")):
        rows, cols = np.nonzero(pixels[:, :, i] >= 160)
        if len(rows) >= 12:
            result.append(
                dict(
                    color=name,
                    x=float((cols.mean() + 0.5 - WIDTH / 2) * SCALE),
                    y=float((HEIGHT / 2 - rows.mean() - 0.5) * SCALE),
                    pixels=len(rows),
                )
            )
    return result


def _ik(x: float, y: float, z: float, gap: float) -> np.ndarray:
    """Horizontal two-link inverse kinematics, preserving world-aligned fingers."""
    dy = y - BASE
    offset = acos(hypot(x, dy) / (2 * LINK))
    shoulder, elbow = atan2(dy, x) + offset, -2 * offset
    return np.array([shoulder, elbow, z, -shoulder - elbow, gap, gap])


def _zone(x: float, y: float) -> str:
    return next(
        (name for name, cx in ZONES.items() if abs(x - cx) <= 0.055 and abs(y) <= 0.155), ""
    )


class Grasp:
    """One call to step records one frame. Tick zero is the reset observation."""

    def __init__(self, seed: int, *, policy: Policy | None = None) -> None:
        if type(seed) is not int or not 0 <= seed <= 999999:
            raise ValueError("Invalid tabletop seed")
        self.model = _model(seed)
        self.data = MjData(self.model)
        self.data.qpos[:6] = self.data.ctrl[:] = _ik(0, 0.10, HIGH, OPEN)
        mj_forward(self.model, self.data)
        self.policy = policy
        self.tick = -1
        self.closed = False
        self.status = self.phase = "idle"
        self.error = self.holding = self.action = self.color = self.destination = ""
        self.placing = ""
        self.moves: list[tuple[str, np.ndarray, int]] = []
        self.elapsed = 0
        self.start = self.data.ctrl.copy()
        self.image = _project(self.data)
        self.detections = detect(self.image)

    def _fail(self, reason: str) -> None:
        self.cancel()
        self.status = self.phase = "failed"
        self.error = reason

    def cancel(self) -> None:
        self.moves.clear()
        self.elapsed = 0
        self.data.ctrl[:] = self.data.qpos[:6]
        self.data.ctrl[4:] = CLOSED if self.holding else OPEN
        self.status = self.phase = "idle"
        self.error = ""

    def command(self, action: str, color: str = "", destination: str = "") -> None:
        """Schedule a motion. Only step advances time or applies actuator commands."""
        if self.closed or self.status == "running":
            raise RuntimeError("Tabletop unavailable or busy")
        if (
            (action == "pick" and (color not in COLORS or destination))
            or (action == "place" and (destination not in ZONES or color))
            or (action == "home" and (color or destination))
            or action not in ("pick", "place", "home")
        ):
            raise ValueError("Expected pick(color), place(destination), or home")
        self.action, self.color, self.destination = action, color, destination
        self.placing = self.holding if action == "place" else ""
        self.error = ""
        self.elapsed = 0
        self.status = "running"
        self.start = self.data.ctrl.copy()
        gap = CLOSED if self.holding else OPEN
        if self.start[2] < HIGH - 0.001:
            raised = self.start.copy()
            raised[2] = HIGH
            self.moves.append(("clear", raised, 16))
        if action == "home":
            self.moves.append(("home", _ik(0, 0.1, HIGH, gap), 30))
        elif action == "pick":
            if self.holding:
                self._fail("Already holding a block")
                return
            target = next((d for d in self.detections if d["color"] == color), None)
            if not target:
                self._fail("Target missing from camera")
                return
            if self.policy is None:
                x, y = target["x"], target["y"]
            else:
                try:
                    x, y = map(float, self.policy(self.image, color))
                except ArithmeticError, TypeError, ValueError, RuntimeError:
                    self._fail("Visual policy did not produce a waypoint")
                    return
            if not (isfinite(x) and isfinite(y) and abs(x) < 0.41 and -0.23 <= y <= 0.18):
                self._fail("Target outside workspace")
                return
            self.moves.extend(
                [
                    ("approach", _ik(x, y, HIGH, OPEN), 28),
                    ("lower", _ik(x, y, LOW, OPEN), 16),
                    ("close", _ik(x, y, LOW, CLOSED), 11),
                    ("lift", _ik(x, y, HIGH, CLOSED), 18),
                ]
            )
        else:
            if not self.holding:
                self._fail("Pick a block first")
                return
            x = ZONES[destination]
            available = [
                y
                for y in (0.0, -0.12, 0.12)
                if all(
                    d["color"] == self.holding or dist((d["x"], d["y"]), (x, y)) > 0.10
                    for d in self.detections
                )
            ]
            if not available:
                self._fail("Drop zone full")
                return
            y = available[0]
            self.moves.extend(
                [
                    ("carry", _ik(x, y, HIGH, CLOSED), 36),
                    ("lower", _ik(x, y, LOW, CLOSED), 16),
                    ("release", _ik(x, y, LOW, OPEN), 10),
                    ("retreat", _ik(x, y, HIGH, OPEN), 16),
                ]
            )
        self.phase = self.moves[0][0]

    def _contacts(self) -> list[str]:
        touched = ["", ""]
        for contact in self.data.contact:
            a, b = (self.model.geom(i).name for i in contact.geom)
            if b in ("left", "right"):
                a, b = b, a
            if a in ("left", "right") and b in COLORS:
                touched[int(a == "right")] = b
        return touched

    def _advance(self) -> None:
        if not self.moves:
            mj_step(self.model, self.data, nstep=SUBSTEPS)
            return
        self.phase, goal, ticks = self.moves[0]
        for _ in range(SUBSTEPS):
            self.elapsed += 1
            u = self.elapsed / (ticks * SUBSTEPS)
            self.data.ctrl[:] = self.start + (goal - self.start) * (u * u * (3 - 2 * u))
            mj_step(self.model, self.data)

    def _check(self, left: bool, right: bool) -> None:
        """Check encoder states, image detections and binary pad contacts only."""
        if self.holding and self.phase == "release" and not (left or right):
            self.holding = ""
        if self.holding and self.phase != "release" and not (left and right):
            self.holding = ""
            self._fail("Lost contact")
            return
        if not self.moves or self.elapsed < self.moves[0][2] * SUBSTEPS:
            return
        # A completed setpoint ramp alone does not establish that the arm moved.
        # The fingers deliberately stop on contact before their closed setpoint.
        error = abs(self.data.qpos[:4] - self.data.ctrl[:4])
        if np.any(error > (0.015, 0.015, 0.003, 0.015)):
            self._fail("Arm missed joint waypoint")
            return
        if self.phase in ("close", "lift"):
            center = self.data.body("palm").xpos[:2]
            centered = any(
                d["color"] == self.color and dist(center, (d["x"], d["y"])) < 0.025
                for d in self.detections
            )
            if not (left and right and centered):
                self.holding = ""
                self._fail("No two-sided grasp on target")
                return
            self.holding = self.color
        elif self.phase == "release":
            if left or right:
                self._fail("Block did not release")
                return
        elif self.phase == "retreat":
            placed = any(
                d["color"] == self.placing and _zone(d["x"], d["y"]) == self.destination
                for d in self.detections
            )
            if not placed or left or right:
                self._fail("Block not visible in requested zone after release")
                return
        self.moves.pop(0)
        self.elapsed = 0
        self.start = self.data.ctrl.copy()
        if not self.moves:
            self.status = "complete"

    def _blocks(self) -> list[Record]:
        blocks = []
        for color in COLORS:
            body = self.data.body(color)
            x, y, z = body.xpos.tolist()
            zone = _zone(x, y) if abs(z - 0.025) < 0.002 and color != self.holding else ""
            blocks.append(
                dict(color=color, x=x, y=y, z=z, yaw=atan2(body.xmat[3], body.xmat[0]), zone=zone)
            )
        return blocks

    def step(self) -> Record:
        return self._step(None)

    def step_action(self, control: Sequence[float]) -> Record:
        """Apply six joint target samples over one frame, bypassing the task planner.

        Call step() once for the initial observation. Targets are shoulder and
        elbow angles, vertical travel, wrist angle and two jaw half apertures
        (radians and metres). This interface controls only the simulated arm.
        """
        if self.tick < 0 or self.moves:
            raise RuntimeError("Reset first and cancel queued motions before direct joint control")
        goal = np.asarray(control, dtype=float)
        if goal.shape != (6,) or not np.all(np.isfinite(goal)):
            raise ValueError("Expected six finite joint targets")
        if np.any(goal < (-4, -4, 0.015, -5, 0.012, 0.012)) or np.any(
            goal > (4, 4, 0.18, 5, 0.06, 0.06)
        ):
            raise ValueError("Joint targets outside the tabletop envelope")
        return self._step(goal)

    def _step(self, goal: np.ndarray | None) -> Record:
        if self.closed:
            raise RuntimeError("Tabletop episode ended")
        begin = perf_counter_ns()
        self.tick += 1
        if self.tick:
            if goal is None:
                self._advance()
            else:
                self.phase = self.action = "direct"
                self.status = "idle"
                self.color = self.destination = self.error = ""
                start = self.data.ctrl.copy()
                increment = (goal - start) / SUBSTEPS
                for i in range(1, SUBSTEPS + 1):
                    self.data.ctrl[:] = start + i * increment
                    mj_step(self.model, self.data)
            mj_forward(self.model, self.data)
            self.image = _project(self.data)
            self.detections = detect(self.image)
        contacts = self._contacts()
        if goal is None:
            self._check(bool(contacts[0]), bool(contacts[1]))
        else:
            # Contact identity is for replay only. No control uses this annotation.
            self.holding = contacts[0] if contacts[0] == contacts[1] else ""
        blocks = self._blocks()
        d = self.data
        joints = [[0, BASE, 0], [0, BASE, 0.24], d.body("elbow").xpos.tolist()]
        x, y, z = d.body("palm").xpos.tolist()
        joints.extend([[x, y, 0.24], [x, y, z + 0.065]])
        grasp = dict(
            status=self.status,
            phase=self.phase,
            error=self.error,
            action=self.action,
            color=self.color,
            destination=self.destination,
            holding=self.holding,
            table=[0.96, 0.64],
            joints=joints,
            fingers=[d.body(name).xpos.tolist() for name in ("left", "right")],
            aperture=float(sum(d.qpos[4:6])),
            contacts=contacts,
            blocks=blocks,
            zones=[dict(name=name, x=x, y=0, w=0.16, h=0.36) for name, x in ZONES.items()],
            camera=dict(
                width=WIDTH,
                height=HEIGHT,
                image=_png(self.image),
                detections=[dict(d) for d in self.detections],
            ),
            state=d.qpos[:6].tolist(),
            control=d.ctrl.tolist(),
        )
        done = "timeout" if self.tick >= LIMIT else None
        if done:
            self.close()
        return dict(
            tick=self.tick,
            t=self.tick / HZ,
            dt=1 / HZ,
            limit=LIMIT,
            backend="mujoco",
            decision=self.phase,
            done=done,
            grasp=grasp,
            ms=(perf_counter_ns() - begin) / 1e6,
        )

    def close(self) -> None:
        self.closed = True

"""Local or fixed-host SSH episodes. All browser input travels as data on stdin."""

from __future__ import annotations

import json
import math
import os
import re
import select
import subprocess
import sys
import time
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from missions import Table

import gymnasium as gym
from driving import SCENARIOS, Driving
from navigation import Episode
from policies import DIGESTS, LOAD_VARIANTS, REVISIONS, Actor
from robotics_sim.conditions import set_conditions
from robotics_sim.geometry import capsule_geometry
from search_gaits import controls

from robotics_lab.warehouse import WAREHOUSE_METHODS

Record = dict[str, Any]
TASKS = {"humanoid": "Humanoid-v5", "ant": "Ant-v5", "swimmer": "Swimmer-v5"}


def _traction_gait(gaits: Record) -> Record:
    """Precompute the oscillator midpoint once. Both backends keep Sprint feedback."""
    sprint, stride = gaits["sprint"], gaits["stride"]
    blend = {
        name: [a + 0.5 * (b - a) for a, b in zip(sprint[name], stride[name], strict=True)]
        for name in ("phase", "amplitude", "bias")
    }
    frequency = sprint["frequency_hz"]
    return sprint | {
        "blend": blend | {"frequency_hz": frequency + 0.5 * (stride["frequency_hz"] - frequency)}
    }


class Body:
    """Advance the controller at each environment step and sample the resulting geometry."""

    def __init__(self, mode: str, seed: int, options: Record) -> None:
        signal = options["policy"]
        if signal in DIGESTS and mode != "humanoid":
            raise ValueError("Trained actor requires Humanoid-v5")
        if signal == "gait" and mode not in ("ant", "swimmer"):
            raise ValueError("Gait requires Ant-v5 or Swimmer-v5")
        if signal in ("heading", "stride", "sprint", "traction") and mode != "ant":
            raise ValueError("Heading feedback requires Ant-v5")
        if signal not in (
            *DIGESTS,
            "gait",
            "heading",
            "stride",
            "sprint",
            "traction",
            "passive",
            "wave",
            "pulse",
        ):
            raise ValueError("Unknown policy")
        self.backend = options.get("backend", "cpp")
        if self.backend not in ("cpp", "python"):
            raise ValueError("Unknown body backend")
        if type(options["effort"]) not in (int, float):
            raise ValueError("Expected numeric effort")
        self.effort = float(options["effort"])
        if not 0 <= self.effort <= 1:
            raise ValueError("Expected effort between zero and one")
        self.signal = signal
        self.gait = {}
        if signal in ("gait", "heading", "stride", "sprint", "traction"):
            gaits = json.loads(Path(__file__).with_name("gaits.json").read_text())
            if signal == "traction":
                self.gait = _traction_gait(gaits)
                self.traction_mode = "sampling"
                self.contact_ratio: float | None = None
            else:
                self.gait = gaits[signal if signal in ("stride", "sprint") else mode]
        self.actor = Actor(signal) if signal in DIGESTS else None
        self.limit = 500 if self.actor else 450
        self.finished = False
        self.native = None
        self.conditions = {}
        self.impulse = options.get("impulse_y", 0.0)
        if type(self.impulse) not in (int, float) or not -30 <= self.impulse <= 30:
            raise ValueError("Expected a finite lateral impulse between -30 and 30 N s")
        if mode != "humanoid" and self.impulse != 0:
            raise ValueError("Only Humanoid supports a lateral impulse")
        self.impulse_step = options.get("impulse_step", 40)
        if type(self.impulse_step) is not int or not 1 <= self.impulse_step <= 1000:
            raise ValueError("Expected a 1-based impulse step in [1, 1000]")
        if "impulse_step" in options and not self.impulse:
            raise ValueError("Configure a nonzero Humanoid impulse before setting its step")
        reset = options.get("reset_noise")
        if reset is not None and (
            mode != "humanoid" or type(reset) not in (int, float) or not 0 <= reset <= 0.1
        ):
            raise ValueError("Invalid Humanoid reset noise")
        if mode != "humanoid" and "payload_offset_m" in options:
            raise ValueError("Offset payloads require Humanoid-v5")
        if mode == "swimmer" and ("friction" in options or "payload" in options):
            raise ValueError("Swimmer does not support ground or ballast trials")
        kwargs = {"reset_noise_scale": reset} if reset is not None else {}
        self.env = gym.make(TASKS[mode], **kwargs)
        try:
            env = self.env.unwrapped
            if mode in ("ant", "humanoid"):
                friction = options.get("friction", 1.0)
                payload = options.get("payload", 0.0)
                offset = options.get("payload_offset_m", 0.0)
                kg = set_conditions(
                    env.model, env.data, friction=friction, payload=payload, payload_offset_m=offset
                )
                self.conditions = dict(
                    friction=friction, payload=payload, payload_kg=kg, impulse_y=self.impulse
                )
                if self.impulse:
                    self.conditions["impulse_step"] = self.impulse_step
                if mode == "humanoid" and payload:
                    self.conditions["payload_offset_m"] = offset
            self.obs, _ = self.env.reset(seed=seed)
            if self.backend == "cpp":
                from robolab_bodies import Body as NativeBody

                references = ()
                if signal in LOAD_VARIANTS:
                    from payload import reference

                    references = (reference(0.0)[0], reference(0.1)[0])
                self.native = NativeBody(
                    mode,
                    env.model,
                    env.data,
                    self.obs,
                    signal,
                    self.effort,
                    self.actor.weights if self.actor else {},
                    self.gait,
                    self.impulse,
                    self.impulse_step,
                    references,
                )
            else:
                self.start_x, self.start_y = map(float, env.data.qpos[:2])
                self.total = self.squared = self.filtered_vy = self.estimated_y = 0.0
                self.torso = env.model.body("torso").id if self.impulse else None
                self.tick = self.steps = 0
                self.stride = max(1, round(1 / (30 * env.dt)))
        except BaseException:
            self.env.close()
            raise
        if self.native is not None:
            # The native runner owns its own copy of both the model and reset state.
            self.env.close()
            self.env = None

    def step(self) -> Record:
        if self.finished:
            raise RuntimeError("Reset the finished simulation")
        start = time.perf_counter()
        frame = self.native.step() if self.native is not None else self._python_step()
        self.finished = frame["done"] is not None
        frame.update(
            **self.conditions,
            backend=self.backend,
            decision=self.signal,
            stamp_ns=round(frame["t"] * 1e9),
        )
        if self.actor:
            frame.update(
                limit=self.limit, revision=REVISIONS[self.signal], actor_sha256=self.actor.digest
            )
        else:
            frame.pop("inference_ms", None)
        frame["ms"] = (time.perf_counter() - start) * 1000
        return frame

    def _update_traction(self, dt: float) -> None:
        """Use unclipped normal forces to select a gait once before command 65."""
        if not 0 < self.steps <= 64:
            return
        for i in range(30, 105, 6):
            x, y, z = map(float, self.obs[i : i + 3])
            if 0.02 < z < 0.999:
                self.contact_ratio = max(self.contact_ratio or 0.0, math.sqrt(x * x + y * y) / z)
        if self.steps != 64:
            return
        if self.contact_ratio is None or self.contact_ratio >= 0.58:
            self.traction_mode = "sprint"
            return
        previous = self.gait["frequency_hz"]
        if self.contact_ratio < 0.365:
            self.traction_mode = "low"
            self.gait["frequency_hz"] = 1.25
        else:
            self.traction_mode = "blend"
            self.gait.update(self.gait["blend"])
        shift = 2 * math.pi * (previous - self.gait["frequency_hz"]) * (self.steps * dt)
        self.gait["phase"] = [p + shift for p in self.gait["phase"]]

    def _python_step(self) -> Record:
        env = self.env.unwrapped
        model, data = env.model, env.data
        reward = 0.0
        end = None
        applied_y = 0.0
        inference_ns = 0
        if self.tick:
            for _ in range(self.stride):
                if self.actor:
                    begin = time.perf_counter_ns()
                    action = self.actor.action(
                        self.obs[:45].copy() if self.signal in LOAD_VARIANTS else self.obs
                    )
                    inference_ns += time.perf_counter_ns() - begin
                else:
                    if self.signal == "traction":
                        self._update_traction(env.dt)
                    action = controls(
                        "gait" if self.signal in ("stride", "sprint", "traction") else self.signal,
                        self.gait,
                        self.effort,
                        data.time,
                        model.actuator_ctrlrange[:, 1],
                        self.obs,
                    )
                    if self.signal in ("stride", "sprint", "traction"):
                        vy = float(self.obs[14])
                        self.filtered_vy += 0.2 * (vy - self.filtered_vy)
                        self.estimated_y += env.dt * vy
                        w, x, y, z = map(float, self.obs[1:5])
                        yaw = math.atan2(2 * (w * z + x * y), w * w + x * x - y * y - z * z)
                        gains = self.gait["feedback"]
                        error = (
                            0.8 * yaw
                            + gains["yaw_rate"] * float(self.obs[18])
                            + gains["velocity"] * self.filtered_vy
                            + gains["displacement"] * self.estimated_y
                        )
                        action[::2] += self.effort * gains["steering"] * max(-0.1, min(0.1, error))
                self.squared += sum(float(u) ** 2 for u in action)
                push = self.steps + 1 == self.impulse_step and self.impulse != 0
                if push:
                    data.xfrc_applied[self.torso, 1] = self.impulse / env.dt
                    applied_y = self.impulse
                try:
                    self.obs, r, terminated, truncated, _ = self.env.step(action)
                finally:
                    if push:
                        data.xfrc_applied[self.torso, 1] = 0
                self.steps += 1
                reward += float(r)
                if terminated or truncated:
                    end = "terminated" if terminated else "timeout"
                    break
        pts, radii = capsule_geometry(model, data)
        self.total += reward
        if self.tick >= self.limit:
            end = end or "timeout"
        frame = dict(
            tick=self.tick,
            t=float(data.time),
            dt=float(env.dt * self.stride),
            done=end,
            segments=pts.round(5).tolist(),
            radii=radii.tolist(),
            contacts=int(data.ncon),
            reward=reward,
            body=data.xpos[1].tolist(),
            steps=self.steps,
            control_rms=math.sqrt(self.squared / (self.steps * model.nu)) if self.steps else 0.0,
            applied_y=applied_y,
            inference_ms=inference_ns / 1e6,
            episode_return=self.total,
            forward_m=float(data.qpos[0]) - self.start_x,
            lateral_m=float(data.qpos[1]) - self.start_y,
        )
        if self.signal == "traction":
            frame.update(traction_mode=self.traction_mode, contact_ratio=self.contact_ratio)
        if self.signal in LOAD_VARIANTS:
            estimator = self.actor.estimator
            frame["estimated_payload"] = estimator.estimate if estimator else None
            frame["load_gain"] = float(estimator.gain) if estimator else 1.0
            if self.signal == "tqc-identify":
                frame["identified_payload"] = estimator.identified_payload if estimator else None
                frame["identified_offset_m"] = estimator.identified_offset_m if estimator else None
        self.tick += 1
        return frame

    def close(self) -> None:
        self.finished = True
        self.native = None
        if self.env is not None:
            self.env.close()
            self.env = None


def local(mode: str, seed: int, options: Record) -> Body | Episode | Driving | Table:
    if mode == "grasp":
        from missions import Table

        return Table(seed, options["policy"])
    if mode in SCENARIOS:
        return Driving(mode, seed, options)
    if mode in TASKS:
        return Body(mode, seed, options)
    if options.get("reasoning", "baseline") not in ("baseline", "agent"):
        raise ValueError("Unknown Studio reasoning option")
    run = Episode(
        mode,
        seed,
        # Old workers and clients have no workflow negotiation.
        safety=options.get("safety", "legacy"),
        reasoning=options.get("reasoning", "baseline"),
        **{
            k: options[k]
            for k in ("noise", "dropout", "delay", "obstacle", *WAREHOUSE_METHODS)
            if k in options
        },
    )
    run.agent.guidance = options.get("guidance", "local")
    run.agent.controller = options.get("controller", "baseline")
    run.agent.goal = (run.agent.goal[0], options["goal"])
    run.agent.speed_cap = options["cap"]
    return run


class Remote:
    """Use a pinned SSH alias. Do not forward credentials or expose a remote web port."""

    def __init__(self, host: str, mode: str, seed: int, options: Record) -> None:
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.-]{0,100}", host):
            raise ValueError("Invalid SSH alias")
        self.process = subprocess.Popen(
            [
                "/usr/bin/ssh",
                "-T",
                "-oBatchMode=yes",
                "-oStrictHostKeyChecking=yes",
                "-oConnectTimeout=5",
                "-oClearAllForwardings=yes",
                "-oForwardAgent=no",
                host,
                "exec sh .robotics-lab/studio/worker.sh",
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
        )
        self.init: Record = dict(mode=mode, seed=seed, options=options)

    def step(self) -> Record:
        pipe = self.process
        assert pipe.stdin and pipe.stdout
        limit = time.monotonic() + (10 if self.init else 3)
        try:
            pipe.stdin.write(json.dumps(self.init).encode() + b"\n")
            self.init = {}
            line = bytearray()
            while not line.endswith(b"\n"):
                if not select.select([pipe.stdout], [], [], max(0, limit - time.monotonic()))[0]:
                    raise TimeoutError("Simulation worker timeout")
                data = os.read(pipe.stdout.fileno(), 65536)
                if not data or len(line) + len(data) > 128000:
                    raise OSError("Invalid worker response")
                line.extend(data)
            return json.loads(line)
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        if self.process.stdin:
            self.process.stdin.close()
        try:
            self.process.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        if self.process.stdout:
            self.process.stdout.close()


if __name__ == "__main__":
    source = sys.stdin.buffer
    run = local(**json.loads(source.readline(2048)))
    try:
        for tick in range(541):
            if tick and source.readline(32) != b"{}\n":
                break
            frame = run.step()
            print(json.dumps(frame, allow_nan=False, separators=(",", ":")), flush=True)
            if frame["done"]:
                break
    finally:
        run.close()

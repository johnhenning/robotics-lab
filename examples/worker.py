"""Local or fixed-host SSH episodes. All browser input travels as data on stdin."""

from __future__ import annotations

import json
import os
import re
import select
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import gymnasium as gym
from navigation import Episode
from policies import DIGESTS, REVISIONS, Actor
from robotics_sim.geometry import capsule_geometry
from search_gaits import controls

from robotics_lab.warehouse import WAREHOUSE_METHODS

Record = dict[str, Any]
TASKS = {"humanoid": "Humanoid-v5", "ant": "Ant-v5", "swimmer": "Swimmer-v5"}


class Body:
    """Advance the controller at each environment step and sample the resulting geometry."""

    def __init__(self, mode: str, seed: int, options: Record) -> None:
        signal = options["policy"]
        if signal in DIGESTS and mode != "humanoid":
            raise ValueError("Trained actor requires Humanoid-v5")
        if signal == "gait" and mode not in ("ant", "swimmer"):
            raise ValueError("Gait requires Ant-v5 or Swimmer-v5")
        if signal == "heading" and mode != "ant":
            raise ValueError("Heading feedback requires Ant-v5")
        if signal not in (*DIGESTS, "gait", "heading", "passive", "wave", "pulse"):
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
        if signal in ("gait", "heading"):
            self.gait = json.loads(Path(__file__).with_name("gaits.json").read_text())[mode]
        self.actor = Actor(signal) if signal in DIGESTS else None
        self.limit = 500 if self.actor else 450
        self.finished = False
        self.native = None
        self.env = gym.make(TASKS[mode])
        try:
            self.obs, _ = self.env.reset(seed=seed)
            env = self.env.unwrapped
            if self.backend == "cpp":
                from robolab_bodies import Body as NativeBody

                self.native = NativeBody(
                    mode,
                    env.model,
                    env.data,
                    self.obs,
                    signal,
                    self.effort,
                    self.actor.weights if self.actor else {},
                    self.gait,
                )
            else:
                self.start_x, self.start_y = map(float, env.data.qpos[:2])
                self.total = 0.0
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

    def _python_step(self) -> Record:
        env = self.env.unwrapped
        model, data = env.model, env.data
        reward = 0.0
        end = None
        inference_ns = 0
        if self.tick:
            for _ in range(self.stride):
                if self.actor:
                    begin = time.perf_counter_ns()
                    action = self.actor.action(self.obs)
                    inference_ns += time.perf_counter_ns() - begin
                else:
                    action = controls(
                        self.signal,
                        self.gait,
                        self.effort,
                        data.time,
                        model.actuator_ctrlrange[:, 1],
                        self.obs,
                    )
                self.obs, r, terminated, truncated, _ = self.env.step(action)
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
            inference_ms=inference_ns / 1e6,
            episode_return=self.total,
            forward_m=float(data.qpos[0]) - self.start_x,
            lateral_m=float(data.qpos[1]) - self.start_y,
        )
        self.tick += 1
        return frame

    def close(self) -> None:
        self.finished = True
        self.native = None
        if self.env is not None:
            self.env.close()
            self.env = None


def local(mode: str, seed: int, options: Record) -> Body | Episode:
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

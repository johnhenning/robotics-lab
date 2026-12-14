"""Cross-repository integration. Keep the base package independent of heavy extras."""

from __future__ import annotations

import argparse
import json
import time
from collections import Counter, defaultdict
from dataclasses import asdict
from math import dist, hypot, sqrt
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np
from control_lab import PID, lqr, mpc, proportional
from motion_planning_lab import astar, blocked, conservative_astar
from perception_lab import OccupancyGrid, ScanTracker, Segmenter
from prediction_lab import closest_approach, predict
from prediction_lab.risk import trajectory_risk
from reasoning_lab import NavigationTask, decide
from reasoning_lab.agent import DecisionAgent
from robotics_belief import Gaussian, nees, nis
from robotics_core import Stamp
from robotics_core.transport import Channel
from robotics_sim.crossing import GOAL, HZ, LENGTH, PRIOR, START, WALL, Crossing, Observation

from robotics_lab.navigation import Object, Planner, Route, limit
from robotics_lab.supervision import CommandGate, validate_workflow
from robotics_lab.warehouse import WAREHOUSE_METHODS, add_method_arguments, resolve_methods

if TYPE_CHECKING:
    from reasoning_lab.models import ModelPolicy

TIMEOUT_TICKS = HZ * 18
MODES = {
    "crossing": (True, True),
    "changed": (True, False),
    "original": (False, False),
    "traffic": (False, True),
}


def validate_stress(noise: float, dropout: float, delay: int) -> None:
    for name, value in (("noise", noise), ("dropout", dropout)):
        if type(value) not in (int, float) or not 0 <= value <= 1:
            raise ValueError(f"{name} must be a number in [0, 1]")
    if type(delay) is not int or not 0 <= delay <= TIMEOUT_TICKS:
        raise ValueError(f"delay must be an integer in [0, {TIMEOUT_TICKS}]")


def model_snapshot(policy: ModelPolicy, *, selected: bool = False) -> dict[str, Any]:
    """Per-call scores apply only to the tick that queried the provider."""
    snapshot = policy.snapshot()
    if not selected:
        for key in ("probabilities", "confidence", "call_index"):
            snapshot.pop(key, None)
    return snapshot


class Navigator:
    def __init__(
        self,
        tracker: ScanTracker,
        planner: Planner,
        channel: Channel,
        *,
        methods: dict[str, str] | None = None,
    ) -> None:
        self.methods = resolve_methods(methods or {})
        self.tracker = tracker
        self.planner = planner
        self.channel = channel
        self.history: dict[int, list[tuple[int, tuple[float, float]]]] = defaultdict(list)
        self.pose = Gaussian([START[0] + 0.085, -0.07], np.eye(2) * 0.12**2, 0)
        self.goal = GOAL
        self.speed_cap = 1.05
        self.grid = OccupancyGrid()
        self.task = NavigationTask(["goal"], max_recovery_ticks=TIMEOUT_TICKS + 1)
        self.reasoning = "baseline"
        self.workflow: DecisionAgent | None = None
        self.model_policy: ModelPolicy | None = None
        self.controller = "baseline"
        self.guidance = "local"
        self.threat_id: int | None = None
        self.escape: tuple[float, int] | None = None
        self.pid = [PID(2.8, 0.06, 0.025, 2.0) for _ in range(2)]

    def velocity(self, axis: int, value: float, target: float) -> float:
        error = target - value
        if self.controller == "pid":
            return self.pid[axis].step(error, 1 / HZ)
        if self.controller == "lqr":
            return lqr(error, 1 / HZ, 2.0)
        if self.controller == "mpc":
            return mpc(value, [target] * 12, 1 / HZ, 2.0)
        return proportional(error, 1.2 if self.controller == "gentle" else 2.8, 2.0)

    def observe(self, obs: Observation, previous_limit: str | None = None) -> dict[str, Any]:
        stages = {}
        last = time.perf_counter_ns()

        def mark(label: str) -> None:
            nonlocal last
            now = time.perf_counter_ns()
            stages[label] = (now - last) / 1e6
            last = now

        ns = round(obs.tick * 1e9 / HZ)
        stamp = Stamp("sensor", "sim", ns, ns)
        if not self.channel.send(obs.tick, stamp, obs.local_xy.astype("<f4").tobytes()):
            raise RuntimeError("Scan transport is full")
        msg = self.channel.receive(ns, "sim")
        if msg is None or msg.sequence != obs.tick:
            raise RuntimeError("Missing scan")
        scan = np.frombuffer(msg.payload, "<f4").reshape(-1, 2).astype(float)
        mark("Transport")
        if obs.tick:
            self.pose = self.pose.predict(obs.delta, np.eye(2) * 0.0015**2, ns)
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
                if self.methods["belief"] == "robust":
                    # Cauchy weight on the normalized residual, scale 2.5 standard deviations.
                    inflation = 1 + nis(self.pose, fix, projection) / 2.5**2
                    fix = Gaussian(fix.mean, fix.cov * inflation, ns)
                self.pose = self.pose.condition(fix, projection)
        x, y = map(float, self.pose.mean)
        mark("Localization")
        world = scan + self.pose.mean
        inside = (
            (world[:, 0] > 0.06)
            & (world[:, 0] < LENGTH - 0.06)
            & (np.abs(world[:, 1]) < WALL - 0.06)
        )
        # Present only non-wall returns to the causal scan tracker.
        tracks = self.tracker.update(ns, [tuple(p) for p in scan[inside]], (x, y, 0.0), now_ns=ns)
        mark("Tracking")
        self.grid.update((x, y), world)
        cells = [
            (round(u, 2), round(v, 2), round(p, 2))
            for u, v, p in self.grid.occupied()
            if 0.15 < u < LENGTH - 0.15 and abs(v) < WALL - 0.15
        ]
        mark("Mapping")
        forecasts = {}
        objects = []
        for tr in tracks:
            h = self.history[tr.track_id]
            if h and ns - h[-1][0] > 40_000_000:
                h.clear()
            h.append((ns, tr.position))
            del h[:-18]
            model = self.methods["prediction"]
            forecast = (
                predict(
                    h,
                    (0.25, 0.5, 1.0),
                    adaptive=model == "adaptive",
                    acceleration_sigma_mps2=0.0 if model == "linear" else 1.5,
                )
                if len(h) >= 8
                else ()
            )
            if forecast:
                forecasts[tr.track_id] = forecast
            moving = tr.velocity is not None and hypot(*tr.velocity) > 0.19
            objects.append(
                Object(tr.track_id, tr.position, tuple(f.position for f in forecast), moving)
            )
        mark("Forecast")
        deviation = 2 * float(np.sqrt(np.trace(self.pose.cov)))
        route = self.planner.plan((x, y), self.goal, objects, deviation)
        # Compare holding with short lateral escapes when the cart is in a crossing path.
        # Use the estimated state and visible tracks, never simulator actor positions.
        if self.guidance == "interactive" and route.decision == "yield":
            moving_tracks = [
                tr for tr in tracks if tr.velocity is not None and hypot(*tr.velocity) > 0.19
            ]

            def gap(velocity: tuple[float, float], hazard: int | None = None) -> float:
                return min(
                    (
                        closest_approach(
                            (x, y),
                            velocity,
                            tr.position,
                            tr.velocity,
                            horizon_s=1.5,
                            radius_m=0.55 + deviation,
                        ).clearance_m
                        for tr in moving_tracks
                        if hazard is None or tr.track_id == hazard
                    ),
                    default=10.0,
                )

            conflict = route.hazard if gap((0.0, 0.0), route.hazard) < 0 else None
            if self.escape and abs(self.escape[0] - x) >= 0.72:
                self.escape = None
            if len(scan) >= 120 and (
                self.escape or (conflict is not None and conflict == self.threat_id)
            ):
                candidates = []
                for sign in (1, -1):
                    # Reject a blocked corridor, even if the previous tick chose this side.
                    if np.any(
                        (scan[:, 0] * sign > 0)
                        & (scan[:, 0] * sign < 1.25)
                        & (np.abs(scan[:, 1]) < 0.40)
                    ):
                        continue
                    clearance = gap((sign * self.speed_cap, 0.0))
                    if clearance > 0:
                        candidates.append(
                            (bool(self.escape and sign == self.escape[1]), clearance, sign)
                        )
                if candidates:
                    _, _, sign = max(candidates)
                    route = Route("clear_lane", (x + sign, y), route.hazard)
                    if not self.escape or self.escape[1] != sign:
                        self.escape = (x, sign)
            self.threat_id = conflict
        else:
            self.threat_id = None
        if route.decision != "clear_lane":
            self.escape = None
        target = route.waypoint
        reason = decide(localized=deviation < 0.2, blocked=route.decision == "detour")
        mark("Planning")
        event = None
        if self.workflow is not None:
            event = self.workflow.step(
                tick=obs.tick,
                goal=self.goal,
                position=(x, y),
                localized=deviation < 0.2,
                route=route.decision,
                hazard=route.hazard,
                scan_count=len(scan),
                previous_limit=previous_limit,
            )
            if self.model_policy is not None:
                event["model"] = model_snapshot(
                    self.model_policy, selected=event["reason"] == "Policy selection"
                )
            mark("Reasoning")
        vx, vy = limit(
            self.velocity(0, x, target[0]),
            self.velocity(1, y, target[1]),
            self.speed_cap,
        )
        decision = route.decision
        if event and event["action"] == "hold" and decision != "yield":
            decision = "hold"
        if decision in ("arrived", "yield", "hold") or reason == "relocalize":
            for pid in self.pid:
                pid.reset()
            vx = vy = 0.0
        if reason == "relocalize":
            vx = vy = 0.0
            decision = reason
        # Final short-range check uses current local measurements only.
        speed = hypot(vx, vy)
        if speed > 0:
            u = np.array([vx, vy]) / speed
            along = scan @ u
            mask = (along > 0) & (np.abs(scan @ np.array([-u[1], u[0]])) < 0.27)
            if mask.any() and blocked(float(along[mask].min()), speed * 0.10, 0.28):
                vx = vy = 0.0
                decision = "brake"
        mark("Control")
        # Shadow analysis receives no simulator references and never changes commands.
        risks = {}
        for key, path in forecasts.items():
            ego = [(f.target_ns, (x + vx * f.horizon_s, y + vy * f.horizon_s)) for f in path]
            risks[str(key)] = trajectory_risk([(1.0, path)], ego, 0.47, ego_sigma_m=deviation / 2)
        planner = conservative_astar if self.guidance == "interactive" else astar
        candidate = planner((x, y), self.goal, cells, margin=0.08 + deviation)
        task = self.task.tick(
            ns,
            localized=deviation < 0.2,
            blocked=None if decision in ("yield", "brake", "hold") else decision == "detour",
            reached="goal" if decision == "arrived" else None,
        )
        mark("Shadow")
        return dict(
            reasoning=self.reasoning,
            agent=event,
            warehouse_methods=self.methods.copy(),
            guidance=self.guidance,
            controller=self.controller,
            occupied=cells,
            candidate=[[round(a, 4), round(b, 4)] for a, b in candidate],
            risk=risks,
            cov=self.pose.cov.tolist(),
            advisory=reason,
            reason={
                "clear_lane": "Projected conflict while stationary",
                "yield": "Predicted conflict",
                "hold": event["reason"] if event else "Hold",
                "brake": "Near return",
                "arrived": "Goal tolerance",
                "detour": "Map obstruction",
                "relocalize": "Pose uncertainty",
                "continue": "Route open",
            }[decision],
            task=asdict(task),
            hazard=route.hazard,
            stages=stages,
            stamp_ns=ns,
            t=obs.tick / HZ,
            tick=obs.tick,
            ego=[x, y],
            sigma=deviation,
            goal=list(self.goal),
            action=[float(vx), float(vy)],
            decision=decision,
            waypoint=list(target),
            map_change=self.planner.box,
            scan=world[::4].round(3).tolist(),
            objects=[vars(o) for o in objects],
        )


class Episode:
    def __init__(
        self,
        mode: str,
        seed: int,
        *,
        noise: float = 0.006,
        dropout: float = 0,
        delay: int = 0,
        obstacle: str = "scenario",
        pass_memory: bool = False,
        calibrated_segmenter: bool = False,
        safety: str = "supervised",
        reasoning: str = "baseline",
        model_policy: ModelPolicy | None = None,
        **methods: str,
    ) -> None:
        validate_workflow(safety, reasoning)
        choices = resolve_methods(
            methods, pass_memory=pass_memory, calibrated_segmenter=calibrated_segmenter
        )
        if (reasoning == "model") != (model_policy is not None):
            raise ValueError("Model mode requires an explicit Python policy")
        supervisor = None
        if safety == "supervised":
            try:
                from robotics_safety.planar import supervise
            except ImportError as exc:
                raise RuntimeError(
                    "Supervised simulation requires the robotics-safety sibling with planar support"
                ) from exc
            supervisor = supervise
        workflow = None
        if model_policy is not None:
            workflow = DecisionAgent(policy=model_policy, policy_name=model_policy.provider)
        elif reasoning == "apple":
            from reasoning_lab.apple import ApplePolicy

            workflow = DecisionAgent(policy=ApplePolicy(), policy_name="apple")
        elif reasoning == "agent":
            workflow = DecisionAgent()
        validate_stress(noise, dropout, delay)
        changed, actor = MODES[mode]
        self.env = Crossing(
            changed=changed, crossing=actor, seed=seed, range_noise=noise, dropout=dropout
        )
        self.gate = CommandGate(delay, supervisor)
        self.scan: list[tuple[float, float]] = []
        self.manual: tuple[float, float] | None = None
        self.intervention: str | None = None
        self.edited = False
        if obstacle != "scenario":
            self.edit(obstacle, seed)
        segmenter = Segmenter()
        if choices["perception"] == "fixed-gap":
            # The gap limit still splits groups, but the ray chord cannot split them earlier.
            segmenter = Segmenter(noise_m=segmenter.gap_m)
        elif choices["perception"] == "calibrated":
            # Adjacent independent range errors differ with standard deviation sqrt(2) * sigma.
            tolerance = max(segmenter.noise_m, 3 * sqrt(2) * noise)
            segmenter = Segmenter(noise_m=tolerance)
        self.agent = Navigator(
            ScanTracker(segmenter=segmenter),
            Planner(pass_memory=choices["planning"] == "pass-memory"),
            Channel(
                frame="sensor",
                clock="sim",
                capacity=2,
                policy="fifo",
                max_age_ns=50_000_000,
                max_payload_bytes=8192,
            ),
            methods=choices,
        )
        self.agent.workflow = workflow
        self.agent.model_policy = model_policy
        self.agent.reasoning = reasoning
        self.frame: dict[str, Any] = {}
        self.mode = mode
        self.seed = seed

    def edit(self, obstacle: str, seed: int) -> None:
        rng = np.random.default_rng(seed)
        choices = {
            "clear": None,
            "north": (6.35, 1.45),
            "south": PRIOR,
            "center": (6.35, 0.0),
            "seeded": (float(rng.uniform(5.2, 7.2)), float(rng.uniform(-1.7, 1.7))),
        }
        self.env.set_box(choices[obstacle])

    def intervene(self, command: str) -> None:
        vectors = {
            "east": (0.6, 0),
            "west": (-0.6, 0),
            "northward": (0, 0.6),
            "southward": (0, -0.6),
            "stop": (0, 0),
        }
        if command in vectors:
            self.manual = vectors[command]
        elif command in ("spawn", "remove"):
            self.env.set_actor(command == "spawn")
        elif command in ("clear", "north", "south", "center", "seeded"):
            self.edit(command, self.seed)
        else:
            raise ValueError("Unknown intervention")
        self.edited |= command not in vectors
        self.intervention = command

    def step(self) -> dict[str, Any]:
        start = time.perf_counter_ns()
        previous = self.frame.get("decision")
        audit = self.gate.apply(
            self.frame.get("stamp_ns", 0),
            tuple(self.frame.get("action", (0.0, 0.0))),
            self.scan,
            manual=self.manual,
            edited=self.edited,
            initial=not self.frame,
            veto=previous in ("brake", "hold", "yield", "relocalize", "arrived"),
        )
        self.manual = None
        self.edited = False
        filtered = time.perf_counter_ns()
        if self.frame:
            self.env.advance(*audit["velocity"])
        obs = self.env.sense()
        sensed = time.perf_counter_ns()
        self.scan = obs.local_xy.tolist()
        feedback = audit["reason"]
        if feedback in ("accepted", "stationary", "legacy"):
            feedback = "brake" if previous == "brake" else None
        frame = self.agent.observe(obs, feedback)
        frame["stages"]["Safety"] = (filtered - start) / 1e6
        frame["stages"]["Physics + scan"] = (sensed - filtered) / 1e6
        frame["safety"] = audit
        frame["applied"] = audit["velocity"]
        frame["intervention"] = getattr(self, "intervention", None)
        self.intervention = None
        truth = self.env.reference()
        done = (
            "contact"
            if truth.contact
            else (
                "goal"
                if frame["decision"] == "arrived"
                else ("timeout" if frame["tick"] >= TIMEOUT_TICKS else None)
            )
        )
        frame.update(
            nees=nees(self.agent.pose, truth.cart, stamp_ns=frame["stamp_ns"], frame="world"),
            cart=truth.cart,
            box=truth.box,
            actor=truth.actor,
            prior=PRIOR,
            clearance=truth.clearance,
            error=dist(frame["ego"], truth.cart),
            done=done,
            ms=(time.perf_counter_ns() - start) / 1e6,
        )
        self.frame = frame
        return frame

    def close(self) -> None:
        self.agent.channel.close()


def trial(
    mode: str,
    seed: int,
    paced: bool,
    *,
    safety: str = "supervised",
    reasoning: str = "baseline",
    model_policy: ModelPolicy | None = None,
    guidance: str = "local",
    controller: str = "baseline",
    obstacle: str = "scenario",
    spin_ns: int = 0,
    pass_memory: bool = False,
    calibrated_segmenter: bool = False,
    noise: float = 0.006,
    dropout: float = 0.0,
    delay: int = 0,
    **methods: str,
) -> dict[str, Any]:
    validate_workflow(safety, reasoning, paced)
    if guidance not in ("local", "interactive") or controller not in (
        "baseline",
        "gentle",
        "pid",
        "lqr",
        "mpc",
    ):
        raise ValueError("Unknown planner or controller")
    if spin_ns and not paced:
        raise ValueError("Spin requires paced execution")
    episode = Episode(
        mode,
        seed,
        safety=safety,
        reasoning=reasoning,
        model_policy=model_policy,
        obstacle=obstacle,
        pass_memory=pass_memory,
        calibrated_segmenter=calibrated_segmenter,
        noise=noise,
        dropout=dropout,
        delay=delay,
        **methods,
    )
    episode.agent.guidance = guidance
    episode.agent.controller = controller
    frames = []

    def update(i: int) -> None:
        if not frames or not frames[-1]["done"]:
            frames.append(episode.step())

    timings = []
    try:
        if paced:
            from robotics_runtime import Task, run
            from robotics_runtime.telemetry import summarize

            events = run(
                [Task(33333333, TIMEOUT_TICKS + 1, update, budget_ns=15_000_000)], spin_ns=spin_ns
            )
            timings = [e._asdict() for e in events[: len(frames)]]
        else:
            while not frames or not frames[-1]["done"]:
                update(len(frames))
        summary = dict(
            outcome=frames[-1]["done"],
            safety_reasons=dict(Counter(f["safety"]["reason"] for f in frames)),
            constrained_ticks=sum(
                f["safety"]["target_mps"] < f["safety"]["requested_mps"] for f in frames
            ),
            agent_actions=dict(Counter(f["agent"]["action"] for f in frames if f["agent"])),
            agent_reasons=dict(Counter(f["agent"]["reason"] for f in frames if f["agent"])),
            samples=len(frames),
            position_rmse=float(np.sqrt(np.mean([f["error"] ** 2 for f in frames]))),
            goal_error=dist(frames[-1]["cart"], GOAL),
            min_clearance=min(f["clearance"] for f in frames),
            decisions=sorted({f["decision"] for f in frames}),
            transport=episode.agent.channel.stats(),
            handler_p99_ms=float(np.percentile([f["ms"] for f in frames], 99)),
        )
        if model_policy is not None:
            summary["model"] = model_snapshot(model_policy)
        if paced:
            ready = [(t["finish_ns"] - t["release_ns"]) * 1e-6 for t in timings]
            summary.update(
                lane=asdict(summarize(events[: len(frames)])[0]),
                misses=sum(t["missed"] for t in timings),
                ready_p99_ms=float(np.percentile(ready, 99)),
            )
        config = dict(
            safety=safety,
            reasoning=reasoning,
            guidance=guidance,
            controller=controller,
            obstacle=obstacle,
            spin_ns=spin_ns,
            **episode.agent.methods,
            pass_memory=episode.agent.methods["planning"] == "pass-memory",
            calibrated_segmenter=episode.agent.methods["perception"] == "calibrated",
            paced=paced,
            noise=noise,
            dropout=dropout,
            delay=delay,
        )
        if model_policy is not None:
            config["model"] = {k: summary["model"][k] for k in ("provider", "name", "limit")}
        return dict(
            mode=mode, seed=seed, config=config, frames=frames, summary=summary, timings=timings
        )
    finally:
        episode.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    add_method_arguments(parser)
    parser.add_argument("--pass-memory", action="store_true")
    parser.add_argument(
        "--calibrated-segmenter",
        action="store_true",
        help="Experimental scan segmentation tolerance based on configured range noise",
    )
    parser.add_argument("--paced", action="store_true")
    parser.add_argument("--seeds", nargs="+", type=int, default=[41])
    parser.add_argument("--modes", nargs="+", choices=MODES, default=list(MODES))
    parser.add_argument("--safety", choices=("legacy", "supervised"), default="supervised")
    parser.add_argument("--reasoning", choices=("baseline", "agent", "apple"), default="baseline")
    parser.add_argument("--guidance", choices=("local", "interactive"), default="local")
    parser.add_argument(
        "--controller", choices=("baseline", "gentle", "pid", "lqr", "mpc"), default="baseline"
    )
    parser.add_argument(
        "--obstacle",
        choices=("scenario", "seeded", "center", "clear", "north", "south"),
        default="scenario",
    )
    parser.add_argument("--spin-ns", type=int, default=0)
    parser.add_argument(
        "--noise", type=float, default=0.006, help="Range noise standard deviation in metres [0, 1]"
    )
    parser.add_argument(
        "--dropout", type=float, default=0.0, help="Independent beam loss probability [0, 1]"
    )
    parser.add_argument(
        "--delay",
        type=int,
        default=0,
        help=f"Additional command delay in 30 Hz ticks [0, {TIMEOUT_TICKS}]",
    )
    args = parser.parse_args()
    selected = {k: vars(args)[k] for k in WAREHOUSE_METHODS if k in vars(args)}
    try:
        resolve_methods(
            selected, pass_memory=args.pass_memory, calibrated_segmenter=args.calibrated_segmenter
        )
        validate_workflow(args.safety, args.reasoning, args.paced)
        validate_stress(args.noise, args.dropout, args.delay)
    except ValueError as exc:
        parser.error(str(exc))
    args.output.mkdir(parents=True)
    for mode in args.modes:
        for seed in args.seeds:
            record = trial(
                mode,
                seed,
                args.paced,
                safety=args.safety,
                reasoning=args.reasoning,
                guidance=args.guidance,
                controller=args.controller,
                obstacle=args.obstacle,
                spin_ns=args.spin_ns,
                pass_memory=args.pass_memory,
                calibrated_segmenter=args.calibrated_segmenter,
                noise=args.noise,
                dropout=args.dropout,
                delay=args.delay,
                **selected,
            )
            with (args.output / f"{mode}-{seed}.json").open("x") as output:
                json.dump(record, output, allow_nan=False, separators=(",", ":"))
            print(mode, seed, record["summary"], flush=True)

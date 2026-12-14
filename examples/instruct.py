"""Review or run a simulated instruction using the same mission runner as Studio."""

import argparse
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from driving import SCENARIOS
from missions import Service
from navigation import Episode
from robotics_viz.studio import MODES, Library, Session
from worker import local


def setup(root: Path, mode: str, seed: int, engine: str, policy: str) -> Session:
    if policy != "visual" and mode != "grasp":
        raise ValueError("Only the tabletop supports an arm policy")
    service = Service(probe=engine == "apple")
    if engine not in service.engines:
        raise ValueError("Selected interpreter unavailable")
    if policy == "learned" and not service.learned:
        raise ValueError("Train Table VLA first and set ROBOLAB_POLICY_DIR to its directory")
    s = Session(
        Episode,
        Library(root),
        {"Mac mini": local},
        supervision=mode in MODES,
        driving=True,
        road_sensors=True,
        missions=service,
    )
    s.reset(mode, seed, options={"policy": policy} if mode == "grasp" else None)
    return s


def preview(s: Session, text: str, engine: str = "local") -> dict[str, Any]:
    plan = s.command(
        dict(
            generation=s.generation, tick=s.frames[-1]["tick"], op="plan", text=text, engine=engine
        )
    )
    if "error" in plan:
        raise ValueError(plan["error"])
    return plan


def execute(s: Session, p: dict[str, Any]) -> dict[str, Any]:
    s.command(dict(generation=p["generation"], tick=p["tick"], id=p["id"], op="execute"))
    while s.running:
        s.advance()
    return s.frames[-1]["mission"]


def main() -> None:
    parser = argparse.ArgumentParser(prog=os.environ.get("ROBOLAB_CLI_PROG"), description=__doc__)
    parser.add_argument("--text", required=True)
    parser.add_argument("--seed", type=int, default=41)
    parser.add_argument("--mode", choices=("grasp", *SCENARIOS, *MODES), default="grasp")
    parser.add_argument("--engine", choices=("local", "apple"), default="local")
    parser.add_argument("--policy", choices=("visual", "learned"), default="visual")
    parser.add_argument("--preview", action="store_true", help="Print a plan without advancing")
    parser.add_argument("--output", type=Path, help="New Studio JSON file")
    args = parser.parse_args()
    try:
        with TemporaryDirectory() as directory:
            s = setup(Path(directory), args.mode, args.seed, args.engine, args.policy)
            assert s.episode is not None
            try:
                p = preview(s, args.text, args.engine)
                print(json.dumps(p["steps"]))
                if args.preview:
                    return
                result = execute(s, p)
                print(json.dumps(dict(result, tick=s.frames[-1]["tick"])))
                if args.output:
                    args.output.parent.mkdir(parents=True, exist_ok=True)
                    with args.output.open("x") as out:
                        json.dump(
                            dict(mode=s.mode, seed=s.seed, config=s.options, frames=s.frames),
                            out,
                            separators=(",", ":"),
                            allow_nan=False,
                        )
                if result["status"] != "complete":
                    raise SystemExit(1)
            finally:
                s.episode.close()
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()

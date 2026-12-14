"""Run one shared simulation, optionally behind an owner-restricted Tailscale Serve proxy."""

import argparse
import json
import os
from functools import partial
from pathlib import Path

from missions import Service
from navigation import Episode
from policies import available
from robotics_viz.experiments import Experiments
from robotics_viz.studio import Library, Target, serve
from worker import Remote, local

from robotics_lab.catalog import installed
from robotics_lab.warehouse import WAREHOUSE_METHODS


def main() -> None:
    parser = argparse.ArgumentParser(prog=os.environ.get("ROBOLAB_CLI_PROG"), description=__doc__)
    parser.add_argument(
        "--legacy-only", action="store_true", help="Run without the planar gate and agent controls"
    )
    parser.add_argument("--recordings", type=Path, default=Path("reports/studio"))
    parser.add_argument("--port", type=int, default=8788)
    parser.add_argument("--origin", default="", help="HTTPS origin of a trusted Serve proxy")
    parser.add_argument("--source", help="Label for a batch of trusted navigation logs")
    parser.add_argument("--ingest", nargs="+", type=Path, help="Import JSON logs and exit")
    parser.add_argument("--testbench", help="Trusted SSH alias for a preinstalled worker")
    parser.add_argument("--previews", type=Path, help="Paired sensor preview directory")
    args = parser.parse_args()
    if args.ingest:
        if not args.source:
            parser.error("Set --source for this batch")
        library = Library(args.recordings)
        for path in args.ingest:
            record = json.loads(path.read_bytes())
            meta = library.save(
                record["mode"], record["seed"], record["frames"], args.source, record.get("config")
            )
            print(path.name, meta["id"])
        return
    owner = os.environ.get("ROBOTICS_STUDIO_OWNER", "") if args.origin else ""
    if args.origin and not owner:
        parser.error("Set ROBOTICS_STUDIO_OWNER for remote access")
    targets: dict[str, Target] = {"Mac mini": local}
    if args.testbench:
        targets["Testbench"] = partial(Remote, args.testbench)
    serve(
        Episode,
        args.recordings,
        args.port,
        origin=args.origin,
        login=owner,
        targets=targets,
        policies=[*available(), "traction"],
        previews=args.previews,
        experiments=Experiments(installed()),
        body_controls=True,
        heading_control=True,
        body_trials=True,
        locomotion=True,
        disturbances=True,
        driving=True,
        road_sensors=True,
        missions=Service(),
        supervision=not args.legacy_only,
        warehouse_methods=WAREHOUSE_METHODS if not args.legacy_only else None,
    )


if __name__ == "__main__":
    main()

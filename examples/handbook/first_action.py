"""Find the first frame where a headless trial requests a given action."""

import argparse
import json
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("--decision", default="clear_lane")
    args = parser.parse_args()
    run = json.loads(args.trial.read_bytes())
    print(run["summary"]["outcome"], len(run["frames"]))
    for frame in run["frames"]:
        if frame["decision"] == args.decision:
            print(frame["tick"], frame["waypoint"], frame["reason"])
            return
    print(f"No {args.decision} decision recorded")


if __name__ == "__main__":
    main()

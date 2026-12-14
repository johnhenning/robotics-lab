"""Print the final decision changes in paired crossing reports."""

import argparse
import json
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    parser.add_argument("--seeds", type=int, nargs="+", default=[925, 932])
    args = parser.parse_args()
    for seed in args.seeds:
        for label, folder in (("before", args.before), ("after", args.after)):
            run = json.loads((folder / f"crossing-{seed}.json").read_bytes())
            if run["seed"] != seed or run["mode"] != "crossing":
                parser.error(f"Unexpected trial for seed {seed} in {folder}")
            frames = run["frames"]
            changes = [
                (f["tick"], f["decision"])
                for a, f in zip(frames, frames[1:])
                if a["decision"] != f["decision"]
            ]
            print(seed, label, run["summary"]["outcome"], len(frames), changes[-4:])


if __name__ == "__main__":
    main()

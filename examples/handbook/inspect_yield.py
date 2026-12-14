"""Find the first yield decision in a navigation recording."""

import argparse
import json
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, help="Navigation trial JSON file")
    args = parser.parse_args()
    record = json.loads(args.recording.read_text())
    frame = next((f for f in record["frames"] if f["decision"] == "yield"), None)
    if frame is None:
        print("No yield decision in this recording.")
    else:
        keys = ("tick", "stamp_ns", "hazard", "applied", "action", "reason")
        print(json.dumps({key: frame[key] for key in keys}, indent=2))
    print(json.dumps(record["summary"], indent=2))


if __name__ == "__main__":
    main()

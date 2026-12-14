"""Summarize tracking coverage and final aligned trajectory error."""

import argparse
import json
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="RGB-D benchmark directory containing results.json")
    args = parser.parse_args()
    report = json.loads((args.run / "results.json").read_text())
    score = report["metrics"]["final"]
    print(f"Sampled frames {report['sampled_frames']}, matched poses {score['matched_poses']}")
    print(f"Tracking coverage {report['estimate_fraction']:.2%}")
    print(f"Scoring coverage {report['sampled_gt_match_fraction']:.2%}")
    print(f"Alignment {score['alignment']}, ATE RMSE {score['ate_rmse_m'] * 1000:.1f} mm")
    print("Push latency in ms", report["statistics"]["push_latency_ms"])


if __name__ == "__main__":
    main()

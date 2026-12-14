"""Headless regression for a moving obstacle reversing into a stopped cart."""

from navigation import trial


def main() -> None:
    for guidance, expected in (("local", "contact"), ("interactive", "goal")):
        record = trial("crossing", 503, False, guidance=guidance, obstacle="seeded")
        frames = record["frames"]
        assert record["summary"]["outcome"] == expected
        assert all(f["guidance"] == guidance for f in frames)
        assert any(f["decision"] == "clear_lane" for f in frames) == (guidance == "interactive")
        assert all(f["stamp_ns"] == round(i * 1e9 / 30) for i, f in enumerate(frames))
        print(guidance, expected, len(frames), record["summary"]["min_clearance"])


if __name__ == "__main__":
    main()

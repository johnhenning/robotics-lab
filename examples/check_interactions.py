"""Headless regression for a moving obstacle reversing into a stopped cart."""

from navigation import trial


def main() -> None:
    for guidance, expected in (("local", "contact"), ("interactive", "goal")):
        record = trial(
            "crossing", 503, False, safety="legacy", guidance=guidance, obstacle="seeded"
        )
        frames = record["frames"]
        assert record["summary"]["outcome"] == expected
        assert all(f["guidance"] == guidance for f in frames)
        assert any(f["decision"] == "clear_lane" for f in frames) == (guidance == "interactive")
        assert all(f["stamp_ns"] == round(i * 1e9 / 30) for i, f in enumerate(frames))
        print(guidance, expected, len(frames), record["summary"]["min_clearance"])

    for seed in (925, 932):
        for memory, expected in ((False, "timeout"), (True, "goal")):
            result = trial(
                "crossing",
                seed,
                False,
                safety="legacy",
                guidance="interactive",
                obstacle="seeded",
                pass_memory=memory,
            )
            assert result["summary"]["outcome"] == expected
            assert result["config"]["pass_memory"] == memory
            print(seed, memory, expected, len(result["frames"]))


if __name__ == "__main__":
    main()

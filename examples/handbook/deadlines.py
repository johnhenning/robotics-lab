"""Score an exact-boundary miss followed by a sample without a deadline."""

from robotics_bench.timing import summarize


def main() -> None:
    scores = summarize([(0.0, 0.0, 0.02), (0.02, 0.021, 0.027)])
    assert scores["deadlines"] == scores["missed"] == 1
    print(scores["ready_p99_ms"], scores["longest"])


if __name__ == "__main__":
    main()

"""Release 30 callbacks in one lane and print the task's timing summary."""

from robotics_runtime import Task, run
from robotics_runtime.telemetry import summarize


def main() -> None:
    samples: list[int] = []
    trace = run([Task(33_333_333, 30, samples.append, budget_ns=15_000_000)])
    assert samples == list(range(30))
    report = summarize(trace)[0]
    print(report.misses, report.overruns, report.completion_hz, report.response_ns)


if __name__ == "__main__":
    main()

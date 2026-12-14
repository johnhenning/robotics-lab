"""Offline checks for the LIBERO log comparator."""

import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

from compare import Record, compare


def fixture(model: str, task: int = 1) -> list[Record]:
    absolute = model == "xvla"
    identity = dict(
        model=model,
        revision=model + "-test",
        device="cpu",
        horizon=30 if absolute else 10,
        control_mode="absolute" if absolute else "relative",
    )
    row = dict(
        **identity,
        seed=41,
        task=task,
        initial="a" * 64,
        prompt="Pick up the bowl",
        steps=12,
        chunks=1 if absolute else 2,
        success=absolute,
        hz=6,
        seconds=2,
    )
    summary = dict(
        **identity,
        trials=1,
        successes=int(absolute),
        seeds=[41],
        scene="scene",
        versions=dict.fromkeys(("torch", "lerobot", "mujoco", "hf-libero"), "test"),
        hz=6,
        load_seconds=1,
        median_ms=3,
        p95_ms=4,
        chunks=row["chunks"],
        chunks_late=0,
        budget_ms=identity["horizon"] * 50,
    )
    return [row, summary]


def write(path: Path, rows: list[Record]) -> None:
    path.write_text("simulator log\n" + "\n".join(map(json.dumps, rows)) + "\nfinished\n")


def main() -> None:
    with TemporaryDirectory() as root:
        a, b = Path(root) / "a", Path(root) / "b"
        write(a, fixture("smolvla"))
        row, summary = fixture("xvla")
        write(b, [row, summary])
        report = compare([a, b])
        assert report == compare([b, a]) and report["trials"] == 1
        assert report["models"]["xvla"] == summary
        assert report["sha256"]["xvla"] == sha256(b.read_bytes()).hexdigest()
        results = report["episodes"][0]["models"]
        assert results["xvla"]["success"] and not results["smolvla"]["success"]
        assert results["xvla"]["steps"] == 12
        for bad in (
            [row],
            [summary],
            [row, row, summary],
            [row, summary, summary],
            fixture("xvla", 2),
            fixture("smolvla"),
            [dict(row, prompt="Open drawer"), summary],
            [dict(row, initial="f" * 64), summary],
            [dict(row, steps=0), summary],
            [dict(row, success=1), summary],
            [row, dict(summary, scene="other")],
            [row, dict(summary, versions=dict(summary["versions"], torch="different"))],
            [dict(row, device="mps"), dict(summary, device="mps")],
            [row, dict(summary, successes=0)],
            [row, dict(summary, trials=2)],
        ):
            write(b, bad)
            try:
                compare([a, b])
            except ValueError:
                continue
            raise AssertionError("Accepted mismatched or incomplete trials")
    print("Paired LIBERO log checks passed")


if __name__ == "__main__":
    main()

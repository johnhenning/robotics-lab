"""Verify the matched preset matrix and make an offline deadline comparison."""

import argparse
import csv
import io
import json
import sys
from contextlib import redirect_stdout
from importlib import import_module
from pathlib import Path

import plotly.graph_objects as go
from colab_matrix import CORE, RUNTIME, SLAM, STACK, campaign
from plotly.subplots import make_subplots
from slam_lab.benchmark import sha256_file, tum_rgb_samples

ARMS = {
    "native-overlap": ("Baseline", "#0065ac", "overlap", "inline"),
    "native-flow": ("Flow", "#b55b00", "flow", "inline"),
    "native-flow-rust": ("Flow + Rust", "#007f67", "flow", "rust"),
}


def score(root: Path, source: Path, output: Path) -> None:
    if (
        (root / "commit").read_text().strip() != SLAM
        or (root / "runtime-commit").read_text().strip() != RUNTIME
        or CORE not in (root / "rust.txt").read_text().splitlines()
    ):
        raise ValueError("Unexpected source revision")
    sys.path.insert(0, str(STACK / "robotics-runtime/examples"))
    sys.path.insert(0, str(STACK / "robotics-bench/src"))
    compare = import_module("compare_slam")
    trials = [t for t in campaign().trials if t.frames is None]
    samples, _ = tum_rgb_samples(source, stride=1)
    inputs = [[t, p.relative_to(source).as_posix(), sha256_file(p)] for t, p in samples]
    arms = []
    for trial in trials:
        _, _, tracking, ingress = ARMS[trial.pipeline]
        directory = root / trial.label / source.name
        if json.loads((directory / "inputs.json").read_text()) != inputs:
            raise ValueError("Unexpected RGB samples or hashes")
        expected = dict(tracking=tracking, release="native", ingress=ingress)
        if json.loads((directory / "results.json").read_text())["pipeline"] != expected:
            raise ValueError("Unexpected pipeline")
        arms.append(
            compare.Arm(trial.label, async_flow=tracking == "flow", rust_rgb=ingress == "rust")
        )
    with redirect_stdout(io.StringIO()) as buf:
        compare.main(root, source, tuple(arms))
    scores = {
        row.split(" ", 1)[0]: json.loads(row.split(" ", 1)[1])
        for row in buf.getvalue().splitlines()
    }
    if list(scores) != [t.label for t in trials]:
        raise ValueError("Incomplete score matrix")
    output.mkdir(parents=True)
    (output / "scores.txt").write_text(buf.getvalue())
    render(root, source.name, output, trials, scores)


def render(root: Path, sequence: str, output: Path, trials: list, scores: dict) -> None:
    fig = make_subplots(
        rows=4,
        cols=1,
        specs=[[{"type": "table"}], [{}], [{}], [{}]],
        shared_xaxes=True,
        vertical_spacing=0.055,
        row_heights=[0.3, 0.235, 0.235, 0.23],
        subplot_titles=[
            "Fixed 30 Hz deadlines · all 798 poses per trial",
            "Baseline · direct tracking",
            "Chained flow · inline RGB",
            "Chained flow · Rust RGB queue",
        ],
    )
    rows = []
    seen = set()
    for t in trials:
        s = scores[t.label]
        name, color, _, _ = ARMS[t.pipeline]
        first = name not in seen
        seen.add(name)
        label = f"{name} {1 if first else 2}"
        rows.append(
            [
                label,
                s["fixed_missed"],
                s["fixed_longest"],
                *[f"{s['ready_p' + str(p) + '_ms']:.1f}" for p in [50, 95, 99]],
                f"{100 * s['online_ate_rmse_m']:.2f}",
                f"{100 * s['corrected_ate_rmse_m']:.2f}",
                f"{s['end_to_end_fps']:.2f}",
            ]
        )
        d = root / t.label / sequence
        with (d / "release.csv").open() as f:
            trace = list(csv.DictReader(f))
        x = [float(a["release_s"]) for a in trace]
        y = [(float(a["online_ready_s"]) - start) * 1000 for a, start in zip(trace, x, strict=True)]
        row = 2 + list(ARMS).index(t.pipeline)
        fig.add_trace(
            go.Scatter(
                name=label,
                x=x,
                y=y,
                line=dict(color=color, width=1.4, dash="solid" if first else "dot"),
                hovertemplate="%{y:.1f} ms",
                mode="lines",
            ),
            row=row,
            col=1,
        )
        if first:
            fig.add_hline(
                y=1000 / 30, line=dict(color="#bb3355", width=1, dash="dash"), row=row, col=1
            )
    fig.add_trace(
        go.Table(
            header=dict(
                values=[
                    "Run",
                    "Misses",
                    "Longest<br>streak",
                    "P50 ms",
                    "P95 ms",
                    "P99 ms",
                    "Online<br>ATE cm",
                    "Corrected<br>ATE cm",
                    "FPS",
                ],
                fill_color="#dfe8ef",
                align="right",
                height=32,
            ),
            cells=dict(
                values=list(zip(*rows, strict=True)),
                fill_color=[["#eff5f8", "#ffffff"] * 3],
                align="right",
                height=26,
            ),
            columnwidth=[125, 70, 70, 68, 68, 68, 81, 87, 60],
        ),
        row=1,
        col=1,
    )
    fig.update_yaxes(title_text="Delay (ms)", rangemode="tozero", matches="y")
    fig.update_xaxes(title_text="Time from first release (s)", row=4, col=1)
    fig.update_layout(
        title_text="TUM fr1/xyz   ·   L4   /   Release to online pose<br><sup>Dashed threshold 33.33 ms   ·   Sim(3) ATE   ·   FPS includes drain   ·   Solid first run, dotted second</sup>",
        template="plotly_white",
        height=1100,
        hovermode="x unified",
        margin=dict(l=65, r=30, t=110, b=110),
        legend=dict(orientation="h", y=-0.065, x=0),
    )
    fig.write_html(output / "deadlines.html", include_plotlyjs=True, config={"displaylogo": False})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifacts", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--source", type=Path, default=STACK / "slam-lab/data/tum/rgbd_dataset_freiburg1_xyz"
    )
    args = parser.parse_args()
    score(args.artifacts, args.source, args.output)

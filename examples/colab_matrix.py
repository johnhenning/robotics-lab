"""Matched TUM comparison. Run from a checkout with sibling source repositories."""

import argparse
import base64
import hashlib
import subprocess
from pathlib import Path

from slam_lab import remote

STACK = Path(__file__).resolve().parents[2]
SLAM = "72f04f2a8a1eccfe95da124e0d21dfb6a2f2cfbb"
RUNTIME = "ae2588566923b809151959c34ea5e6a2ae1dfa36"
CORE = "371fdb0fa33d0849efecedf61e1ce09485b44727"


def archive(repository: str, commit: str, *paths: str) -> bytes:
    return subprocess.check_output(
        ["git", "-C", str(STACK / repository), "archive", "--format=tar.gz", commit, *paths]
    )


def provision() -> str:
    """Only send build inputs from two fixed commits, without git credentials."""
    runtime = archive(
        "robotics-runtime",
        RUNTIME,
        "pyproject.toml",
        "setup.py",
        "include",
        "src",
        "tests",
        "MANIFEST.in",
    )
    rust = archive("robotics-core", CORE, "native")
    return f"""
echo {RUNTIME} > "$out/runtime-commit"
echo {base64.b64encode(runtime).decode()} | base64 -d > ../runtime.tar.gz
echo '{hashlib.sha256(runtime).hexdigest()}  ../runtime.tar.gz' | sha256sum -c -
mkdir ../runtime
tar xzf ../runtime.tar.gz -C ../runtime
uv pip install --no-deps ../runtime
uv pip freeze > "$out/freeze.txt"
.venv/bin/python -m pytest -q ../runtime/tests/test_scheduler.py tests/test_benchmarks.py -k 'paced or scheduler'

export RUSTUP_HOME="$cache/rustup" CARGO_HOME="$cache/cargo"
export PATH="$CARGO_HOME/bin:$PATH"
if ! command -v rustc ; then
    curl -fsSLO https://static.rust-lang.org/rustup/dist/x86_64-unknown-linux-gnu/rustup-init
    curl -fsSLO https://static.rust-lang.org/rustup/dist/x86_64-unknown-linux-gnu/rustup-init.sha256
    sha256sum -c rustup-init.sha256
    chmod +x rustup-init
    ./rustup-init -y --no-modify-path --default-toolchain 1.100.1 --profile minimal
fi
rustc --version > "$out/rust.txt"
grep -q '^rustc 1[.]100[.]1 ' "$out/rust.txt"
echo {CORE} >> "$out/rust.txt"
echo {base64.b64encode(rust).decode()} | base64 -d > ../transport.tar.gz
echo '{hashlib.sha256(rust).hexdigest()}  ../transport.tar.gz' | sha256sum -c -
mkdir ../transport
tar xzf ../transport.tar.gz -C ../transport
cargo test --locked --manifest-path ../transport/native/Cargo.toml
uv build --python "$PWD/.venv/bin/python" --wheel ../transport/native --out-dir ../dist
sha256sum ../dist/*.whl >> "$out/rust.txt"
uv pip install --no-deps ../dist/*.whl
uv pip freeze > "$out/freeze.txt"
.venv/bin/python -c 'import robotics_transport'
.venv/bin/python -m pytest -q tests/test_ingress.py tests/test_benchmarks.py -k 'ingress or paced'
"""


def campaign() -> remote.Campaign:
    return remote.Campaign(
        (
            remote.Replay("smoke", "native-flow-rust", 40),
            remote.Replay("replay", "native-overlap"),
            remote.Replay("async1", "native-flow"),
            remote.Replay("rust1", "native-flow-rust"),
            remote.Replay("rust2", "native-flow-rust"),
            remote.Replay("async2", "native-flow"),
            remote.Replay("baseline2", "native-overlap"),
        ),
        provision,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("check")
    for name in ("run", "recover"):
        cmd = commands.add_parser(name)
        cmd.add_argument("destination", type=Path)
    args = parser.parse_args()
    plan = campaign()
    if args.command == "check":
        script = remote.worker(
            SLAM,
            None,
            "freiburg1_xyz",
            stride=1,
            hybrid_interval=16,
            batched_graph=True,
            trt_mlp=True,
            install_opencv=True,
            campaign=plan,
        )
        subprocess.run(["bash", "-n"], input=script, text=True, check=True)
        print("Script SHA256", hashlib.sha256(script.encode()).hexdigest())
        for trial in plan.trials:
            print(trial)
        return
    argv = [
        "--adc",
        "--commit",
        SLAM,
        "--output",
        str(args.destination),
        "--full",
        "--gpu",
        "L4",
        "--stride",
        "1",
        "--hybrid-interval",
        "16",
        "--batched-graph",
        "--trt-mlp",
    ]
    if args.command == "recover":
        argv.append("--recover")
    remote.main(argv, campaign=plan)


if __name__ == "__main__":
    main()

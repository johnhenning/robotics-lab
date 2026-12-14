"""Compile every native assertion suite against installed provider headers."""

import os
import subprocess
from pathlib import Path

from header_paths import includes, public_headers


def check(paths: list[Path], suite: Path) -> None:
    out = Path("build/tests")
    out.mkdir(parents=True, exist_ok=True)
    flags = ["-std=c++20", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2"]
    flags.extend(f"-I{folder}" for folder in paths)
    for source in sorted(suite.glob("*.cpp")):
        binary = out / source.stem
        subprocess.run([os.environ.get("CXX", "c++"), *flags, source, "-o", binary], check=True)
        subprocess.run([binary], check=True)
        print(f"{source.stem} passed")


def main() -> None:
    os.chdir(Path(__file__).resolve().parent)
    check(includes, Path("tests"))
    check(public_headers(Path("../bodies")), Path("../bodies/tests"))


if __name__ == "__main__":
    main()

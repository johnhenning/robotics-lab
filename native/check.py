"""Compile every native assertion suite against installed provider headers."""

import os
import subprocess
from pathlib import Path

from header_paths import includes


def main() -> None:
    os.chdir(Path(__file__).resolve().parent)
    out = Path("build/tests")
    out.mkdir(parents=True, exist_ok=True)
    flags = ["-std=c++20", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2"]
    flags.extend(f"-I{folder}" for folder in includes)
    for source in sorted(Path("tests").glob("*.cpp")):
        binary = out / source.stem
        subprocess.run([os.environ.get("CXX", "c++"), *flags, source, "-o", binary], check=True)
        subprocess.run([binary], check=True)
        print(f"{source.stem} passed")


if __name__ == "__main__":
    main()

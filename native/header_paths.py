"""Include directories shared by the PEP 517 build and C++ tests."""

import os
import tomllib
from importlib.metadata import PackageNotFoundError, distribution
from pathlib import Path


# Discover the include roots from the installed wheel RECORD. Some providers
# ship package data and others install a conventional prefix/include tree.
def public_headers(folder: Path) -> list[Path]:
    paths = [folder / "include"]
    for requirement in tomllib.loads((folder / "pyproject.toml").read_text())["build-system"][
        "requires"
    ]:
        name, sep, _ = requirement.partition(" @ git+")
        if not sep:
            continue
        dist = distribution(name)
        roots = {
            Path(dist.locate_file(f)).resolve().parents[1]
            for f in dist.files or ()
            if f.parts[-3:-1] == ("include", name.replace("-", "_")) and f.suffix == ".hpp"
        }
        if len(roots) != 1:
            raise RuntimeError(f"Expected public C++ headers in the {name} wheel")
        paths.extend(roots - set(paths))
    return paths


includes = public_headers(Path(__file__).resolve().parent)

if safety := os.environ.get("ROBOLAB_SAFETY_INCLUDE"):
    if not (Path(safety) / "robotics_safety/planar.hpp").is_file():
        raise RuntimeError("Invalid ROBOLAB_SAFETY_INCLUDE")
    includes.append(Path(safety))
else:
    # Private workspaces can provide the optional wheel as a build dependency.
    try:
        supervisor = distribution("robotics-safety")
    except PackageNotFoundError:
        pass
    else:
        matches = [
            f
            for f in supervisor.files or ()
            if f.parts[-3:] == ("include", "robotics_safety", "planar.hpp")
        ]
        if len(matches) != 1:
            raise RuntimeError("Expected a robotics-safety wheel with public headers")
        includes.append(Path(supervisor.locate_file(matches[0])).resolve().parents[1])

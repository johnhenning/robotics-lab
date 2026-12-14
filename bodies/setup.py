"""Build the native Studio runner against the same MuJoCo release as Gymnasium."""

import sys
from importlib.util import find_spec
from pathlib import Path

from pybind11.setup_helpers import Pybind11Extension
from setuptools import setup

spec = find_spec("mujoco")
if not spec or not spec.origin:
    raise RuntimeError("Missing MuJoCo build dependency")
mj = Path(spec.origin).parent
root = Path(__file__).resolve().parents[2]
includes = [
    Path("include"),
    root / "control-lab/src/control_lab/include",
    root / "robotics-sim/include",
]
if sys.platform == "darwin":
    library = mj / "libmujoco.3.17.0.dylib"
    link = []
elif sys.platform.startswith("linux"):
    library = mj / "libmujoco.so.3.17.0"
    link = ["-Wl,-rpath,$ORIGIN/mujoco"]
else:
    raise RuntimeError("The experimental native body runner supports macOS and Linux")
setup(
    ext_modules=[
        Pybind11Extension(
            "robolab_bodies",
            ["src/bindings.cpp"],
            include_dirs=[str(p) for p in [*includes, mj / "include"]],
            depends=[str(header) for folder in includes for header in folder.glob("*/*.hpp")],
            extra_objects=[str(library)],
            extra_link_args=link,
            extra_compile_args=["-ffp-contract=off"],
            cxx_std=20,
        )
    ]
)

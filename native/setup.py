"""Build from the stack checkout using the same headers as the standalone bindings."""

from pathlib import Path

from pybind11.setup_helpers import Pybind11Extension
from setuptools import setup

root = Path(__file__).resolve().parents[2]
sources = (
    "robotics-belief/include",
    "perception-lab/include",
    "prediction-lab/src/prediction_lab/include",
    "motion-planning-lab/include",
    "reasoning-lab/src/reasoning_lab/include",
    "control-lab/src/control_lab/include",
    "robotics-safety/include",
)
includes = [Path("include"), *(root / path for path in sources)]
setup(
    ext_modules=[
        Pybind11Extension(
            "robolab_warehouse",
            ["src/bindings.cpp"],
            include_dirs=list(map(str, includes)),
            depends=[str(header) for folder in includes for header in folder.glob("*/*.hpp")],
            cxx_std=20,
        )
    ]
)

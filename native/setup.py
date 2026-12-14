"""Build from public header wheels and optionally enable the private supervisor."""

from pathlib import Path
from runpy import run_path

from pybind11.setup_helpers import Pybind11Extension, build_ext
from setuptools import setup

# Isolated build backends do not put the source directory on sys.path.
includes = run_path("header_paths.py")["includes"]


class BuildWarehouse(build_ext):
    def build_extensions(self) -> None:
        # The optional supervisor can change without touching the binding source.
        self.force = True
        super().build_extensions()


setup(
    cmdclass={"build_ext": BuildWarehouse},
    ext_modules=[
        Pybind11Extension(
            "robolab_warehouse",
            ["src/bindings.cpp"],
            include_dirs=list(map(str, includes)),
            depends=["pyproject.toml", *map(str, Path("include").glob("*/*.hpp"))],
            cxx_std=20,
        )
    ],
)

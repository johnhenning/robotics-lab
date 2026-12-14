"""Build the native Studio runner against the same MuJoCo release as Gymnasium."""

import sys
import tomllib
from importlib.metadata import distribution
from importlib.util import find_spec
from pathlib import Path

from pybind11.setup_helpers import Pybind11Extension, build_ext
from setuptools import Extension, setup


class BuildBodies(build_ext):
    def build_extension(self, ext: Extension) -> None:
        self.force = True
        super().build_extension(ext)
        if sys.platform == "darwin":
            # MuJoCo's install ID names a framework, but its Python wheel ships
            # the dylib directly inside mujoco/. Only rewrite our extension.
            binary = self.get_ext_fullpath(ext.name)
            self.spawn(
                [
                    "install_name_tool",
                    "-change",
                    f"@rpath/mujoco.framework/Versions/A/{library.name}",
                    f"@rpath/{library.name}",
                    binary,
                ]
            )
            self.spawn(["codesign", "--force", "--sign", "-", binary])


spec = find_spec("mujoco")
if not spec or not spec.origin:
    raise RuntimeError("Missing MuJoCo build dependency")
mj = Path(spec.origin).parent
# Discover the include roots from the installed wheel RECORD. Some providers
# ship package data and others install a conventional prefix/include tree.
includes = [Path("include")]
for requirement in tomllib.loads(Path("pyproject.toml").read_text())["build-system"]["requires"]:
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
    includes.extend(roots - set(includes))
if sys.platform == "darwin":
    library = mj / "libmujoco.3.17.0.dylib"
    link = ["-Wl,-rpath,@loader_path/mujoco"]
elif sys.platform.startswith("linux"):
    library = mj / "libmujoco.so.3.17.0"
    link = ["-Wl,-rpath,$ORIGIN/mujoco"]
else:
    raise RuntimeError("The experimental native body runner supports macOS and Linux")
setup(
    cmdclass={"build_ext": BuildBodies},
    ext_modules=[
        Pybind11Extension(
            "robolab_bodies",
            ["src/bindings.cpp"],
            include_dirs=[str(p) for p in [*includes, mj / "include"]],
            depends=["pyproject.toml", *map(str, Path("include").glob("*/*.hpp"))],
            extra_objects=[str(library)],
            extra_link_args=link,
            extra_compile_args=["-ffp-contract=off"],
            cxx_std=20,
        )
    ],
)

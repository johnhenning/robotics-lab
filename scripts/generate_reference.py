"""Render public Python declarations from local Git snapshots without importing packages."""

import argparse
import ast
import copy
import io
import subprocess
import textwrap
import tokenize
from pathlib import Path

PACKAGES = {
    "robotics-lab": "Compose navigation scenarios and assess experiments",
    "robotics-core": "Timestamp observations and transport messages",
    "robotics-runtime": "Schedule callbacks and measure execution",
    "robotics-sim": "Generate sensor observations and step simulated robots",
    "robotics-viz": "Record geometry and serve interactive simulations",
    "slam-lab": "Estimate motion and evaluate trajectories",
    "robotics-belief": "Propagate uncertainty and correct state estimates",
    "perception-lab": "Project depth, track objects and map occupancy",
    "prediction-lab": "Forecast motion and assess interactions",
    "reasoning-lab": "Select task actions and recovery behavior",
    "motion-planning-lab": "Check clearance and search occupancy grids",
    "control-lab": "Track targets and simulate differential drive",
    "robotics-bench": "Manage datasets and compare deadline measurements",
}
SLAM = {
    "baselines",
    "registry",
    "runner",
    "tum",
    "types",
    "runtime",
    "experiments",
    "approaches",
    "sensors",
    "sensor_experiment",
    "rgbd",
    "rgbd_gaps",
    "evaluation",
    "map_reuse",
    "inertial",
    "lidar_replay",
    "modalities",
}
OUTPUT = Path(__file__).resolve().parents[1] / "handbook" / "api"
Function = ast.FunctionDef | ast.AsyncFunctionDef
Declaration = ast.ClassDef | Function


def git(repo: Path, *args: str) -> str:
    return subprocess.check_output(["git", "-C", str(repo), *args], text=True).rstrip()


def summary(node: ast.Module | Declaration) -> str:
    line = (ast.get_docstring(node) or "").partition("\n")[0]
    # Keep source prose literal even when the site uses an MDX parser.
    return (
        line.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace("{", "&#123;")
        .replace("}", "&#125;")
    )


def signature(node: Function) -> str:
    stub = copy.copy(node)
    stub.body = [ast.Expr(ast.Constant(Ellipsis))]
    stub.decorator_list = [
        d
        for d in node.decorator_list
        if ast.unparse(d)
        in {"property", "staticmethod", "classmethod", "abstractmethod", "overload"}
    ]
    code = ast.unparse(stub).removesuffix("\n    ...") + " ..."
    if max(map(len, code.splitlines())) <= 84:
        return code
    # Break long signatures at parameter boundaries only, preserving nested
    # annotations, positional-only slashes, keyword-only stars and defaults.
    args = ast.unparse(node.args)
    if not args or "\n" in args:
        return code
    depth = 0
    cuts = [0]
    for token in tokenize.generate_tokens(io.StringIO(args).readline):
        if token.type != tokenize.OP:
            continue
        if token.string in "([{":
            depth += 1
        elif token.string in ")]}":
            depth -= 1
        elif token.string == "," and depth == 0:
            cuts.append(token.end[1])
    cuts.append(len(args))
    rows = ["    " + args[a:b].strip() for a, b in zip(cuts, cuts[1:])]
    wrapped = code.replace(f"({args})", "(\n" + "\n".join(rows) + ",\n)", 1)
    try:
        ast.parse(wrapped)
    except SyntaxError:
        return code
    return wrapped


def class_stub(node: ast.ClassDef) -> str:
    stub = copy.copy(node)
    stub.body = [ast.Expr(ast.Constant(Ellipsis))]
    fields = [
        ast.unparse(item)
        for item in node.body
        if isinstance(item, ast.AnnAssign)
        and isinstance(item.target, ast.Name)
        and not item.target.id.startswith("_")
    ]
    for method in node.body:
        if isinstance(method, Function) and (
            not method.name.startswith("_")
            or method.name
            in {"__init__", "__call__", "__enter__", "__exit__", "__iter__", "__next__"}
        ):
            doc = (ast.get_docstring(method) or "").partition("\n")[0]
            fields.append((f"# {doc}\n" if doc else "") + signature(method))
    body = textwrap.indent("\n".join(fields) or "...", "    ")
    return ast.unparse(stub).removesuffix("\n    ...") + "\n" + body


def page(repo: Path) -> str:
    # Pin the tree before enumerating files so a concurrent fetch cannot mix revisions.
    head = git(repo, "rev-parse", "--verify", "origin/main^{commit}")
    revision = git(repo, "log", "-1", "--format=%H", head, "--", "src")
    files = git(repo, "ls-tree", "-r", "--name-only", head, "--", "src").splitlines()
    base = f"https://github.com/johnhenning/{repo.name}"
    parts = [
        f"# {repo.name}",
        PACKAGES[repo.name] + ".",
        f"[All packages](index.md) · [Source at `{revision[:10]}`]({base}/tree/{revision}/src)",
    ]
    if repo.name == "slam-lab":
        parts.append("Selected interfaces for sensor input, tracking, replay and evaluation.")
    for name in files:
        path = Path(name)
        if path.suffix != ".py" or any(p.startswith("_") for p in path.parts[1:-1]):
            continue
        if path.stem.startswith("_") and path.stem != "__init__":
            continue
        if repo.name == "slam-lab" and path.stem not in SLAM:
            continue
        module = ast.parse(git(repo, "show", f"{head}:{name}"), filename=name)
        definitions = [
            d for d in module.body if isinstance(d, Declaration) and not d.name.startswith("_")
        ]
        if not definitions:
            continue
        dotted = ".".join(path.with_suffix("").parts[1:]).removesuffix(".__init__")
        parts.append(f"## `{dotted}`")
        if doc := summary(module):
            parts.append(doc)
        for node in definitions:
            parts.append(f"### `{node.name}`")
            if doc := summary(node):
                parts.append(doc)
            code = class_stub(node) if isinstance(node, ast.ClassDef) else signature(node)
            ast.parse(code)
            parts.append(f"```python\n{code}\n```")
            parts.append(f"[View source]({base}/blob/{revision}/{name}#L{node.lineno})")
    if not any(p.startswith("## ") for p in parts):
        raise ValueError(f"No public declarations in {repo}")
    return "\n\n".join(parts) + "\n"


def index() -> str:
    lines = [
        "# Python API reference",
        "",
        "Choose the package that owns the operation. Each page groups declarations by "
        "defining module and links to the exact source revision.",
        "",
    ]
    lines.extend(f"- [{name}]({name}.md) — {purpose}" for name, purpose in PACKAGES.items())
    lines.extend(
        [
            "",
            "## Reading the signatures",
            "",
            "Class blocks include public annotated fields, defaults, constructors and methods. "
            "A trailing ellipsis stands for the implementation. The generator omits inherited "
            "members, generated constructors, re-exports and private modules. SLAM coverage "
            "focuses on sensor data, estimation and evaluation. Optional dependencies may be "
            "required at runtime.",
            "",
            "## Refresh the reference",
            "",
            "Use Python 3.14 from the workspace containing all 13 sibling checkouts. "
            "Update their local `origin/main` references first. The generator reads Git objects "
            "without importing packages or including uncommitted edits. Source links point "
            "to the latest commit affecting each repository's `src` tree.",
            "",
            "```sh",
            "uv run --no-project --python 3.14 python robotics-lab/scripts/generate_reference.py --workspace .",
            "uv run --no-project --python 3.14 python robotics-lab/scripts/generate_reference.py --workspace . --check",
            "```",
            "",
        ]
    )
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--check", action="store_true", help="Report stale pages without writing")
    args = parser.parse_args()
    pages = {"index": index(), **{name: page(args.workspace / name) for name in PACKAGES}}
    stale = []
    for name, content in pages.items():
        path = OUTPUT / f"{name}.md"
        if path.is_file() and path.read_text(encoding="utf-8") == content:
            continue
        if args.check:
            stale.append(path.name)
        else:
            OUTPUT.mkdir(exist_ok=True, parents=True)
            path.write_text(content, encoding="utf-8")
    if stale:
        raise SystemExit("Stale API pages: " + ", ".join(stale))


if __name__ == "__main__":
    main()

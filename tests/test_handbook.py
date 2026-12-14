"""Keep executable examples in versioned files that users can run with uv."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_handbook_commands() -> None:
    referenced = set()
    for page in (ROOT / "handbook").glob("*.md*"):
        text = page.read_text().replace("\\\n", " ")
        assert not re.search(r"^```(?:python|pycon|py)\b", text, re.M), page
        assert not re.search(r"\bpython[\d.]*\s+(?:-c\b|-?\s*<<)", text), page
        for line in text.splitlines():
            if not line.lstrip().startswith("uv run "):
                continue
            for relative in re.findall(r"\b(examples/[\w/]+\.py)\b", line):
                script = ROOT / relative
                assert script.is_file(), (page, relative)
                referenced.add(script)
    assert set((ROOT / "examples/handbook").glob("*.py")) <= referenced
    assert ROOT / "examples/audit_planner.py" in referenced

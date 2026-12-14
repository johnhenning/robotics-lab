"""Keep executable examples in versioned files that users can run with uv."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_handbook_commands() -> None:
    referenced = set()
    guides = [ROOT / "README.md", *(ROOT / "docs").glob("*.md"), *(ROOT / "handbook").glob("*.md*")]
    for page in guides:
        text = page.read_text().replace("\\\n", " ")
        assert not re.search(r"^```(?:python|pycon|py)\b", text, re.M), page
        assert not re.search(r"\bpython[\d.]*\s+(?:-c\b|-?\s*<<)", text), page
        assert not re.search(r"\buv run [^\n]*\bnumpy==1\.", text), page
        for line in text.splitlines():
            if "uv run " not in line:
                continue
            for relative in re.findall(r"(?<!/)\b(?:robotics-lab/)?(examples/[\w/]+\.py)\b", line):
                script = ROOT / relative
                assert script.is_file(), (page, relative)
                referenced.add(script)
    assert set((ROOT / "examples/handbook").glob("*.py")) <= referenced
    assert ROOT / "examples/audit_planner.py" in referenced

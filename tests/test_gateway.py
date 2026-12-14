import json
from pathlib import Path

import pytest

from robotics_lab.gateway import build


def test_app_entry(tmp_path: Path) -> None:
    apps = tmp_path / "apps"
    apps.mkdir()
    path = apps / "results.json"
    (tmp_path / "home.html").write_text("<!-- apps -->")
    spec = dict(port=9010, title="Results", description="<untrusted>")
    path.write_text(json.dumps(spec))
    routes, page = build(tmp_path)
    assert "path /results /results/*" in routes
    assert "uri strip_prefix /results" in routes
    assert "reverse_proxy 127.0.0.1:9010" in routes
    assert 'href="/results"' in page and "&lt;untrusted&gt;" in page
    path.write_text(json.dumps(dict(spec, strip_prefix=False)))
    assert "strip_prefix" not in build(tmp_path)[0]
    path.write_text(json.dumps(dict(spec, port=8787)))
    with pytest.raises(ValueError):
        build(tmp_path)
    path.rename(apps / "bad name.json")
    with pytest.raises(ValueError):
        build(tmp_path)

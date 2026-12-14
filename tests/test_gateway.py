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


def test_private_handbook(tmp_path: Path) -> None:
    apps = tmp_path / "apps"
    apps.mkdir()
    (apps / "robolab.json").write_text(json.dumps(dict(port=8888, title="Lab", description="Lab")))
    (tmp_path / "home.html").write_text("<!-- apps -->")
    original, home = build(tmp_path)
    assert "/robolab/docs" not in original
    (tmp_path / "handbook").mkdir()
    (tmp_path / "handbook/index.html").write_text("Test")
    routes, updated = build(tmp_path)
    assert updated.startswith(home)
    assert "/robolab/docs/" not in home
    assert updated.count('href="/robolab/docs/"') == 1
    assert "RoboLab Handbook" in updated
    section = routes.split("handle /robolab/docs/* {")[1].split("@robolab path")[0]
    assert "forward_auth 127.0.0.1:8888" in section
    assert "max_conns_per_host 2" in section
    assert section.index("uri /api/state") < section.index("file_server")
    assert f"root * {tmp_path}/handbook" in section
    assert "reverse_proxy 127.0.0.1:8888" in routes

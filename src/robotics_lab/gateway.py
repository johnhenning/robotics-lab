"""Build a private landing page and loopback Caddy routes from one file per app."""

import argparse
import html
import json
import os
import re
import subprocess
import sys
from pathlib import Path


def build(root: Path) -> tuple[str, str]:
    site = root / "site"
    sock = root / "admin.sock"
    if not re.fullmatch(r"[/a-zA-Z0-9._-]+", str(root)):
        raise ValueError("Use a plain path without spaces for the gateway")
    routes = [
        "{",
        f"    admin unix/{sock}",
        "    auto_https off",
        "    log default {",
        "        format filter {",
        "            wrap json",
        "            fields {",
        "                request>headers delete",
        "            }",
        "        }",
        "    }",
        "    persist_config off",
        "}",
        "http://:8787 {",
        "    bind 127.0.0.1",
    ]
    cards = []
    for app in sorted((root / "apps").glob("*.json")):
        name = app.stem
        if not re.fullmatch(r"[a-z][a-z0-9-]{0,47}", name):
            raise ValueError(f"Invalid path name {name}")
        spec = json.loads(app.read_text())
        port = spec["port"]
        if type(port) is not int or not 1 <= port <= 65535 or port == 8787:
            raise ValueError(f"Invalid upstream port for {name}")
        handbook = name == "robolab" and (root / "handbook/index.html").is_file()
        if handbook:
            # Reuse Studio's trusted-proxy owner check, including for search and assets.
            # Path-specific handles take precedence over the parent named matcher.
            routes += [
                "    handle /robolab/docs {",
                "        redir * /robolab/docs/ 308",
                "    }",
                "    handle /robolab/docs/* {",
                f"        forward_auth 127.0.0.1:{port} {{",
                "            uri /api/state",
                # Bound simultaneous connections to the shared simulation listener.
                "            transport http {",
                "                max_conns_per_host 2",
                "            }",
                "        }",
                "        uri strip_prefix /robolab/docs",
                f"        root * {root}/handbook",
                '        header Cache-Control "private, no-store"',
                '        header X-Robots-Tag "noindex, nofollow"',
                '        header X-Content-Type-Options "nosniff"',
                '        header Referrer-Policy "no-referrer"',
                "        header Content-Security-Policy \"frame-ancestors 'none'; base-uri 'self'\"",
                "        file_server",
                "    }",
            ]
        routes += [
            f"    @{name} path /{name} /{name}/*",
            f"    handle @{name} {{",
        ]
        if type(spec.get("strip_prefix", True)) is not bool:
            raise ValueError("strip_prefix must be true or false")
        if spec.get("strip_prefix", True):
            routes.append(f"        uri strip_prefix /{name}")
        routes += [f"        reverse_proxy 127.0.0.1:{port}", "    }"]
        title = html.escape(spec["title"])
        description = html.escape(spec["description"])
        icon = name if name in ("homelab", "robolab") else "app"
        cards.append(
            f'<a href="/{name}" class="{name}"><div class="art" aria-hidden="true">'
            f'<svg viewBox="0 0 420 180"><use href="#{icon}"/></svg></div>'
            f'<div class="info"><h2>{title}<span aria-hidden="true">↗</span></h2>'
            f"<p>{description}</p></div></a>"
        )
        if handbook:
            cards.append(
                '<a href="/robolab/docs/" class="handbook"><div class="art" aria-hidden="true">'
                '<svg viewBox="0 0 420 180"><use href="#handbook"/></svg></div>'
                '<div class="info"><h2>RoboLab Handbook<span aria-hidden="true">↗</span></h2>'
                "<p>Run your first experiment, extend the stack and explore the APIs.</p></div></a>"
            )
    if not cards:
        raise ValueError("Add at least one app")
    routes += [
        "    handle / {",
        f"        root * {site}",
        '        header Cache-Control "no-store"',
        "        header Content-Security-Policy \"default-src 'none'; style-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'\"",
        "        file_server",
        "    }",
        "    respond /favicon.ico 204",
        "    handle {",
        "        respond 404",
        "    }",
        "}",
    ]
    page = (root / "home.html").read_text().replace("<!-- apps -->", "\n".join(cards))
    return "\n".join(routes) + "\n", page


def apply(root: Path, initial: bool) -> None:
    config, page = build(root)
    site = root / "site"
    site.mkdir(mode=0o700, exist_ok=True)
    pending = root / "Caddyfile.next"
    pending.write_text(config)
    home = site / "index.next"
    home.write_text(page)
    subprocess.run(["caddy", "fmt", "--overwrite", str(pending)], check=True)
    args = ["--adapter", "caddyfile", "--config", str(pending)]
    subprocess.run(["caddy", "validate", *args], check=True)
    if not initial:
        subprocess.run(["caddy", "reload", *args], check=True)
    pending.replace(root / "Caddyfile")
    home.replace(site / "index.html")


if __name__ == "__main__":
    if sys.version_info[:2] != (3, 12):
        raise SystemExit("Run this helper with uv run --no-project --python 3.12 gateway.py")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--initial", action="store_true", help="Prepare files before first start")
    args = parser.parse_args()
    os.umask(0o077)
    apply(Path(__file__).resolve().parent, args.initial)

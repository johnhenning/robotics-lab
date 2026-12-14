# Contribute and publish

## Develop one component

Start with a clean topic branch or a separate Git worktree in the owning repository. Preserve the existing implementation as a baseline. Define the frame, clock, shape, units, failure behavior and configuration before connecting another repository. Publish the dependency first, then the integration and examples.

From that Python package's root run the checks in its CI workflow. For `robotics-lab` use Python 3.12 and uv.

```sh
uv sync --locked
uv run --no-sync ruff check .
uv run --no-sync ruff format --check .
uv run --no-sync pyrefly check
uv run --no-sync pytest -q
uv build --wheel
```

Run native tests and at least one integrated scenario when the change crosses a boundary. Keep trace artifacts under ignored report paths. Record seeds, versions, failures and hardware alongside metrics. Keep private addresses, credentials, recordings, datasets and weights out of source control.

## Build this Docusaurus site

The text lives in `robotics-lab/handbook`. The Docusaurus app, CSS, sidebar and npm lockfile live in `robotics-lab/website`. Use Node 22.12+ and npm. From the workspace root run the following commands.

```sh
cd robotics-lab/website
npm ci
npm run build
npm run serve -- --host 127.0.0.1 --port 3111
```

Visit `http://127.0.0.1:3111/robolab/docs/`. Search runs against a locally generated index in the production build. Use `npm start` during editing. For a new guide, add Markdown under `handbook` and add its document ID to `website/sidebars.js`. Use relative Markdown links. See [API regeneration](api/index.md) for package changes.

## Publish on the Mac mini

The private gateway serves only the built files. Set `ROBOLAB_ORIGIN` to the existing private HTTPS origin without a trailing slash before building. This enables the Studio link. The browser requests static assets under `/robolab/docs/`. The gateway checks authorization against Studio before serving them. If Studio is down, the private handbook also becomes unavailable.

1. From `website`, run `npm ci` and `npm run build`. Preview the production output with the command above.
2. Place the contents of `build/` in a fresh versioned directory inside the private gateway folder. Keep source files, logs and secrets outside the published directory.
3. Follow `examples/gateway/README.md` to activate the handbook. Preserve the previous directory and configuration for rollback. Changing static files does not require a simulation restart.
4. Verify an unauthorized request fails and an authenticated browser can load a deep link, search for `Planner` and follow a source link. Check the home page, Homelab and the current Studio run after publishing.

Treat the shared service as a separate release from your local source tree. A documentation update never installs algorithms into an active session.

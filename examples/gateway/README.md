# Private lab gateway

This optional example keeps one Tailscale Serve endpoint on 443. It terminates
HTTPS, then forwards to Caddy on 127.0.0.1:8787. Use only trusted applications
with the same security boundary. All pages share a browser origin. Each app
is responsible for any additional identity restrictions. Keep the gateway
configuration private. The admin socket lives inside that directory.

Copy this directory outside the checkout to a path without spaces, such as
`~/.config/lab-gateway`, with mode 0700. Copy `src/robotics_lab/gateway.py`
there too. Edit or remove the example app files to match the host. With Caddy
on PATH, run `uv run --no-project --python 3.12 gateway.py --initial` in that directory, then
`caddy run --config Caddyfile` under a service manager. Test the upstream
paths locally and check existing Serve handlers before assigning the root
to `http://127.0.0.1:8787`. Never use a public proxy for this configuration.

## Add an app

Create `apps/results.json` with a local port and the card text.

```json
{"title":"Results","description":"Compare recorded trials.","port":9010}
```

Run `uv run --no-project --python 3.12 gateway.py`. This validates and reloads Caddy and replaces the home
page. The example mounts `/results` and `/results/*`. Remove the file and
repeat to unmount it. Lowercase filenames can include digits and hyphens after
the first letter. Each port must refer to a trusted local HTTP service. Check
that the app generates correct links, redirects, cookie paths and API URLs
under its mount. By default it receives requests without the leading prefix.
Use `"strip_prefix": false` if the upstream routes the prefix itself.

The launch page, Caddyfile and admin socket are generated on the host.
Keep deployed config, credentials, identity data and logs out of version control.

## Serve the private handbook

Use the existing owner-restricted Studio upstream with trusted Tailscale
identity headers. Build Docusaurus as described in
[the publish guide](../../handbook/contribute.md). Copy only the build
output into a new versioned directory under the private gateway root.
Point a directory symlink named `handbook` there. Use a temporary symlink
and an atomic rename to change releases. The gateway enables
`/robolab/docs/` when it finds `handbook/index.html` and the robolab app.
Copy the updated generator to the gateway and run `uv run --no-project --python 3.12 gateway.py`
to enable the route on first publish. Every static request passes through
Studio's owner check via a read of `/api/state`. No extra listener is used.
Verify a request without identity to the loopback gateway returns 403,
including for the search index. Check the authorized HTTPS site separately.
Repoint the symlink to roll back the content. To disable the route, move
the symlink aside and rerun the generator.

# Private lab gateway

This optional example keeps one Tailscale Serve endpoint on 443. It terminates
HTTPS, then forwards to Caddy on 127.0.0.1:8787. Use only trusted applications
with the same security boundary. All pages share a browser origin. Each app
is responsible for any additional identity restrictions. Keep the gateway
configuration private. The admin socket lives inside that directory.

Copy this directory outside the checkout to a path without spaces, such as
`~/.config/lab-gateway`, with mode 0700. Copy `src/robotics_lab/gateway.py`
there too. Edit or remove the example app files to match the host. With Caddy
on PATH, run `python3 gateway.py --initial` in that directory, then
`caddy run --config Caddyfile` under a service manager. Test the upstream
paths locally and check existing Serve handlers before assigning the root
to `http://127.0.0.1:8787`. Never use a public proxy for this configuration.

## Add an app

Create `apps/results.json` with a local port and the card text.

```json
{"title":"Results","description":"Compare recorded trials.","port":9010}
```

Run `python3 gateway.py`. This validates and reloads Caddy and replaces the home
page. The example mounts `/results` and `/results/*`. Remove the file and
repeat to unmount it. Lowercase filenames can include digits and hyphens after
the first letter. Each port must refer to a trusted local HTTP service. Check
that the app generates correct links, redirects, cookie paths and API URLs
under its mount. By default it receives requests without the leading prefix.
Use `"strip_prefix": false` if the upstream routes the prefix itself.

The launch page, Caddyfile and admin socket are generated on the host.
Keep deployed config, credentials, identity data and logs out of version control.

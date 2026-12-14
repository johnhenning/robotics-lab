# Studio HTTP API

Studio serves one shared episode and an optional, independent LIBERO job
per process. Each browser handles replay independently. Reading state
leaves the simulation unchanged. See [mission instructions](studio.md#mission-and-worker-api)
for previewing and executing a plan on the shared episode.

## Connect to Studio

Direct access uses loopback on port 8788 by default. Use the exact host
`127.0.0.1` or `localhost` and include the port. Anyone with local access
to that socket can control Studio. Keep the listener on loopback.

For a private deployment, the base is the authorized HTTPS origin plus
the mount path, typically `/robolab`. The trusted proxy strips the mount
and supplies the authenticated `Tailscale-User-Login`. The server requires
the configured owner from `ROBOTICS_STUDIO_OWNER` and an HTTPS `--origin`.
The proxy must discard client-supplied identity headers. Never supply
them yourself. There is no separate Studio API token.

The [experiment pages](studio.md#choose-an-experiment) accept direct GET
requests at `/simulation/warehouse`, `/simulation/driving`,
`/simulation/locomotion`, `/simulation/grasping` and `/simulation/vla`.
The browser still recognizes `/simulation#vla`. Navigation leaves both
simulations unchanged. `POST /api/control` manages the shared episode.
`POST /api/vla` manages the separate policy job.

## Read current state and events

These examples use curl and jq against a local instance.

```sh
base=http://127.0.0.1:8788
curl -fsS "$base/api/state" | jq '{generation, sequence, running, mode, seed, frame: .frame.t}'
curl -fsS "$base/api/recordings" | jq '.[0]'
curl -fsS "$base/api/datasets" | jq '.[].key'
curl -fsSN "$base/api/live"
```

Stop the final command with Ctrl+C. The server-sent events stream sends
an initial `data:` line containing a complete state object, then sends
updates when `sequence` changes. Each event ends with a blank line.
An idle connection receives a `: idle` comment about every eight seconds.
Reconnecting returns the latest state. Slow clients can skip updates.
Use a recording when you need every saved frame.

`GET /api/state` and the stream share these fields.

| Fields | Meaning |
|---|---|
| `generation`, `sequence` | Episode revision for commands and update counter for this process. Reset increments both. |
| `mode`, `seed`, `target`, `options` | Active scenario, seed, worker and settings. |
| `environments`, `targets`, `policies` | Available modes, configured workers and advertised learned policies. |
| `instructions`, `engines`, `learned`, `vla` | Mission availability, instruction engines, learned tabletop policy and optional LIBERO worker. Query `/api/vla` for its separate catalog. |
| `running`, `speed`, `error` | Clock active, pacing multiplier and worker failure flag. |
| `frame` | Latest sample including episode `run_id`, elapsed seconds `t` and optional terminal outcome `done`. |

## Driving frames

When `road_sensors` is true, the Mac mini worker accepts `city`, `highway`,
`merge`, `crosswalk`, `braking` and `random`. This example uses generation 1
on an isolated test server. Substitute the generation from the current state.

```json
{
  "op": "reset", "generation": 1, "target": "Mac mini",
  "mode": "random", "seed": 41,
  "options": {"profile": "normal", "traffic": "busy", "sensing": "fusion"}
}
```

Choose `normal` or `cautious`, `standard` or `busy`, and an integer seed
from 0 through 999999. Sensing accepts `fusion` (default), `camera-off`,
`lidar-off` or `oracle`. Workers advertising only `driving` accept the five
fixed scenes without a sensing option. Start, pause, speed, step, save
and reset apply to driving. Cart interventions are unavailable.

| Snapshot field | Meaning |
|---|---|
| `tick`, `t`, `dt`, `limit` | Tick 0 through 590, seconds, 1/30 s interval, tick limit |
| `stamp_ns` | Integer simulation time, tick × 1,000,000,000 divided by 30 and rounded down |
| `decision`, `done` | Action and outcome, null until goal, collision or timeout |
| `road.mode`, `road.profile`, `road.traffic`, `road.sensing` | Confirmed experiment settings |
| `road.layout` | Realized scenario, junction, lane width in `lane`, lane count, offset, ramp endpoints and start XY |
| `road.path`, `road.goal_x` | Ordered XY route points and finish coordinate in metres |
| `road.target_speed`, `road.steering`, `road.accel` | Command for the next interval in m/s, radians and m/s² |
| `road.ego`, `road.actors`, `road.signal`, `clearance` | Reference state, true signal and minimum signed footprint gap for evaluation |

Fusion and outage frames include `road.sensor`. Oracle and older recordings
have no sensor object. Use `run_id` and `tick` to align all stages of a run.

| Sensor field | Meaning |
|---|---|
| `image` | Base64 RGB8, row-major 128×24 preview, forward in the centre. Empty string with camera off |
| `scan`, `lidar_hits` | Up to 120 preview XY points in the car frame (forward, left) and count before decimation |
| `pose`, `speed`, `sigma` | Estimated map [x, y, yaw], measured speed and position standard deviation per axis |
| `fixes`, `nis` | Accepted reflector count and normalized innovation squared. Ignore NIS when the count is zero |
| `signal`, `detections` | Image-based light state, including unknown or none, and count of fused detections |
| `tracks` | Estimated ID, kind, x, y, vx, vy, position sigma, seconds since last match in `age`, and three future XY points at 0.5, 1 and 2 s |
| `risk`, `override` | Heuristic proximity score from 0 to 1 and guard reason. Ignore the score during a sensor or localization stop |

Map X points east, Y north, yaw counterclockwise from east in radians.
Distances are in metres and velocities in m/s. Reference actors have
`id`, `kind`, `x`, `y`, `yaw`, `speed`, `length` and `width`. Track IDs
are independent. Do not join them to reference IDs. Recordings store
the estimated state and preview streams for inspection. Rerun the seeded
experiment for the full-resolution sensor inputs.

## Warehouse decision fields

`supervision` announces support on the local Mac mini warehouse. On that
target the options include `safety` (`supervised` or `legacy`) and `reasoning`
(`baseline` or `agent`). Agent mode requires supervision. Omit both keys
for Testbench and body tasks. The remote warehouse worker accepts no model
names or prompts. The optional Apple decision model runs in offline CLI episodes.

| Frame field | Time and meaning |
|---|---|
| `safety.source`, `request`, `age_ns` | Source, XY request in m/s after queue or override, and command age at application in simulation nanoseconds |
| `safety.velocity`, `reason`, `gap_m` | Applied XY velocity for the just-finished interval, filter reason and estimated local travel gap in metres when available |
| `safety.requested_mps`, `target_mps` | Magnitudes before and after the filter |
| `agent` | Current high-level action, tool results, options, estimated evidence, feedback and policy. Null for baseline reasoning. |
| `action` | Current controller proposal for a future interval. The applied command is recorded separately in `applied`. |

Older recordings can omit these fields. An audit with `mode: legacy` identifies
an unfiltered final command. See the [decision workflow](planner.md#run-a-supervised-agent).

## Read recordings and sensor data

`GET /api/recordings` returns an array of metadata objects, newest first.
Use a returned `id` of 24 lowercase hexadecimal characters in
`GET /api/recordings/{id}`. The response has two keys.

- `meta` contains `id`, `created` (Unix seconds), `run_id`, `source`,
  `options`, `mode`, `seed`, `count`, `duration` (last sample time in
  seconds) and `outcome` (nullable). Multiple snapshots can share a run ID.
- `frames` contains ordered sample objects. Studio saves 1–600 frames
  within 20,000,000 bytes per file. Warehouse frames separate estimated
  `ego` from reference `cart`. Body frames and older logs can have
  different fields. See [replay](replay.md) for comparisons and imports.

`GET /api/datasets` lists installed preview metadata. Use the returned
`key` in `GET /api/datasets/{key}` for MP4 video. A single byte range
returns HTTP 206. When `cloud` is true, `GET /api/clouds/{key}/{index}`
returns binary data for a zero-based frame below `count`. The 24-byte
header holds the ASCII marker `RDC1`, a uint32 index and two float64
timestamps (RGB then depth). Each nine-byte point holds three signed
int16 coordinates in millimetres followed by three RGB bytes. Numbers
use little-endian encoding.

## Step an isolated simulation

Start a separate instance from the configured `robotics-lab` checkout
after the [quickstart](quickstart.md). If binding fails, stop here.

```sh
uv run robolab studio --port 18788 --recordings reports/http-example
```

In another terminal, run this only against the instance you just started.
The example requires a paused, healthy local crossing with seed 41 and
checks that time advanced in the same episode.

```sh
(
  set -eu
  base=http://127.0.0.1:18788
  state=$(curl --noproxy '*' -fsS "$base/api/state")
  body=$(printf '%s' "$state" | jq -ce '
    select(.target == "Mac mini" and .mode == "crossing" and .seed == 41
      and .running == false and .error == false and (.frame.done | not))
    | {op:"step", generation}')
  after=$(curl --noproxy '*' -fsS "$base/api/control" \
    -H "Origin: $base" -H 'Content-Type: application/json' \
    -H 'X-Simulation: 1' --data "$body")
  printf '%s' "$after" | jq -e --argjson before "$state" '
    select(.frame.run_id == $before.frame.run_id and .frame.t > $before.frame.t)
    | {generation, sequence, t: .frame.t}'
)
```

Stop the separate server with Ctrl+C. Every `POST /api/control` requires
the three headers above, a JSON object of 1–1024 bytes with a matching
`Content-Length`, and the current `generation`. The `Origin` contains only
scheme and authority, excluding any mount path. Generation detects resets
within a process. Other clients can still change the same episode.

| `op` | Additional fields and effect |
|---|---|
| `start`, `pause` | Start or resume a healthy unfinished episode, or pause the clock. |
| `step` | Advance one tick while paused. |
| `speed` | Set numeric `speed` to 0.25, 0.5, 1 or 2. |
| `reset` | Supply `mode` and integer `seed` from 0 to 999999. Optional `target` and `options` default to current values. For the same target and mode, copy its options before editing. Omit local workflow keys when changing to a body task or Testbench. Returns a fresh paused episode with its first sample. |
| `intervene` | A paused local warehouse accepts `command` and advances one tick. Manual requests remain subject to the selected safety mode. Velocity overrides are `east`, `west`, `northward`, `southward`, `stop`. Agent edits are `spawn`, `remove`. Pallet edits are `clear`, `north`, `south`, `center`, `seeded`. |
| `save` | Save a snapshot and return metadata. Other successful commands return the updated state. |

See [Studio controls](studio.md) for worker and environment restrictions.

## LIBERO jobs

Check `vla` in `GET /api/state`. If false, the worker is unavailable and
`POST /api/vla` returns 404. Use the [same three headers](#step-an-isolated-simulation)
and 1024-byte JSON limit as `/api/control`. VLA jobs use their own `id`.
Omit the shared episode’s `generation`.

First send `{"op":"status"}`. The `models` array lists each `id`,
display `label` and allowed `hosts`. An empty list means unavailable.
Choose an advertised pair. `model` defaults to `smolvla` and `host` to
`local`. The [optional Linux worker](studio.md#add-a-linux-gpu-worker)
uses `testbench`. For example, when X-VLA is enabled there, send this body.

```json
{
  "op": "start", "model": "xvla", "host": "testbench", "task": 7, "seed": 41,
  "text": "pick up the black bowl on the stove and place it on the plate"
}
```

Use integer `task` 0–9, integer `seed` 0–999999 and a nonblank, printable
instruction up to 180 characters. Success follows the selected scene’s
goal. Only one job can run at a time. Export the last trace before a new
start replaces it.

| `op` | Request and response |
|---|---|
| `start` | Returns the new job `id` and `starting` status. The first frame may still be pending. |
| `status` | Read the latest `frame` or include `id` and a zero-based `tick` below `count` to inspect a captured frame. `actions` lists the trace so far. |
| `pause`, `resume`, `cancel` | Include the active job’s `id`. Pauses count toward the eight-minute wall limit. |
| `export` | Include the finished job’s `id`. Returns metadata and all captured `frames` when at least one is available. |

Responses identify `model`, `host` and `status`. Status can be `idle`,
`starting`, `running`, `paused`, `success`, `timeout`, `cancelled` or
`failed`. Inspect `reason` after a failure. Each frame reports `tick`,
`t` in seconds, `backend`, `revision` and `inference_ms`. A zero inference
time can mean the worker reused a command from a previous chunk.

`frame.libero` includes `overhead` and `wrist` as base64 PNGs, `success`,
`state`, `control_mode` and the seven values in `action`. State contains
tool XYZ in metres, a rotation vector in radians and two finger positions
in metres. Relative actions contain six normalized motion commands and
grip, each in [−1, 1]. X-VLA uses absolute XYZ in metres, a rotation
vector in radians and grip. The server checks component magnitudes
against 2 m, 3.15 rad and 1 respectively. Tick zero precedes the first action.

## Handle errors

Check the status before parsing JSON. Errors can contain HTML. After
a lost response, inspect state and the catalog before retrying a step,
edit or save. A repeated command can advance twice or save another copy.

| HTTP status | What to check |
|---|---|
| 400 | Invalid body, stale generation, rejected settings or operation incompatible with current state. Read state again. |
| 403 | Host, proxy identity or write headers failed validation. POST also requires the exact control path without a query. |
| 404 | Unknown GET path, missing recording, preview key or cloud frame. Refresh the relevant catalog. |
| 416 | Invalid or unsatisfiable video range. Request one valid byte range. |
| 503 | Worker or I/O failure. Check worker availability, recording storage and the state error flag before recovery. |

## Compare installed methods

`GET /api/methods` returns a `packages` object keyed by command name. Each entry lists method names, descriptions and revisions. `POST /api/methods` uses the same owner, origin and request headers as simulation control. Supply exactly three fields.

```json
{"package":"control-lab","methods":["pid","lqr","mpc"],"seed":41}
```

Choose one to eight distinct registered methods and an integer seed from 0 through 999999. A successful response contains the shared `robolab.trial.v1` report with an experiment ID. The server runs local defaults, accepts one comparison at a time and leaves the current Studio episode alone. A busy server returns HTTP 503. Export results from the [Benchmarks panel](methods.md) to keep them.

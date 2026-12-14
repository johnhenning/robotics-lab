# Replay and compare runs

Use **Recordings** for a saved simulation and **Datasets** for paired
sensor previews. Either view leaves the shared simulation running unless
someone pauses it. For live controls, see [Studio](studio.md).

## Save a moment and return to it

1. In **Live**, start a simulation or step at least once. Select **Save run**.
   Saving captures the server's frames through the current tick. It does
   not pause the episode. Save again later for a longer snapshot.
2. Select **Recordings**. Filter the recorded runs by source and select
   the scenario, seed and save time you want.
3. Drag the timeline to a decision change. Scrubbing pauses playback.
   Use **Step one frame** for the next sample, **Play** to continue or
   **Reset** to return to the first frame. These actions affect only
   your browser.
4. Switch between **Reasoning**, **Planning** and **Control**. The same
   recording and frame stay selected. Compare the reason for the action,
   its target waypoint and the velocity that actually took effect.
5. Pause or scrub before copying the address. A path such as
   `/robolab/control#run=<snapshot-id>&frame=120` reopens that saved
   frame for an authorized viewer on the same server. Use the actual
   address from the browser. The fragment updates when playback pauses.
6. Choose **Live** to rejoin the current shared episode. It may have
   advanced or been reset while you were reviewing the recording.

A snapshot has its own `meta.id`. Two snapshots can have different IDs
while sharing the same episode's `meta.run_id`. Use the snapshot ID for
frame links. A recording replays stored outputs without rerunning physics,
inference or control.

## Compare two runs at the same time

Save one warehouse trial with **Actuation lag** off and a second with
three ticks of lag. Keep host, scenario, seed, controller and speed fixed.

1. Open the longer recording first and go to `/robolab/benchmarks`.
2. Under **Compare with**, select the other recording. The table headings
   show the first six characters of each snapshot ID.
3. Scrub to the same part of the crossing. Both columns summarize frames
   through the cursor time or the end of that recording, whichever came
   first. Check **Through (s)** and **Samples** before interpreting results.
4. Move to the end to compare outcomes. **Partial** means the selected
   frames contain no terminal event. An earlier snapshot can remain
   partial even at its last frame.

**Median** and **p99** summarize tick compute in milliseconds. Warehouse
**RMSE** measures position error in centimetres and **Min gap** reports
minimum reference clearance in metres. Articulated runs show accumulated
reward as **Return**. Live statistics include only samples received by
this browser since connection or reset. Use two recordings for a complete
comparison of saved histories.

## Inspect a sensor sequence

Open `/robolab/datasets` and choose an installed sequence. Use the
video controls to pause and seek, then **−1 frame** or **+1 frame** to
inspect adjacent preview frames. Changing the preview speed leaves the
simulation clock alone. Returning to a subsystem page restores the
in-memory simulation replay position.

- **TUM RGB-D** pairs color with a depth visualization. Near pixels are
  red, far pixels blue and missing returns black. The color scale
  saturates at five metres.
- **EuRoC** presents the stereo pair. These images use their own camera
  timestamps.

Where available, select **Show 3D** on a TUM preview. Drag to turn the
camera-frame point cloud, adjust **Orbit** and **Zoom**, then use **Reset
view**. Check the displayed depth-minus-RGB time offset when boundaries
appear misaligned. The cloud samples every eighth pixel on each axis from
the registered PNG pair. It excludes missing and beyond-five-metre depth.
This view shows one frame at a time without motion compensation.

The 10 Hz videos are lossy previews. Use original sensor files, timestamps
and calibration for accuracy measurements.

## Export or import data

Choose **JSON** in Recordings to download a snapshot. Inspect `meta`
for the source, seed and options. In a warehouse frame, `t` is elapsed
simulation time in seconds, `stamp_ns` is in nanoseconds, `ego` is the
estimated XY position and `cart` is the simulator reference. Positions
are metres. Older recordings can lack newer diagnostic fields.

For a local installation, use the [quickstart](quickstart.md) first.
To import a trusted full navigation trial from `robotics-lab`, run the
following once with a separate recording directory.

```sh
uv run robolab studio --recordings reports/review --source "Local trial" \
  --ingest reports/run-01/crossing-41.json
uv run robolab studio --recordings reports/review
```

The first command expects a headless navigation log with top-level
`mode`, `seed` and `frames`. It writes a snapshot and exits. A downloaded
Studio snapshot already uses the library's `meta` and `frames` format.
Keep original trial logs for complete scheduler traces. Keep recordings
and sensor previews private.

## Troubleshoot playback

| Symptom | What to check |
|---|---|
| The timeline cannot be dragged | Live progress is read-only. Open a recording with at least two frames. |
| A frame link opens the wrong sample | Check the snapshot ID and pause before copying. A frame beyond the saved prefix resolves to its last sample. |
| A comparison row is blank | The selected recording may lack that metric. Compare two runs of the same environment. |
| No previews or 3D option appear | The server needs an installed preview library. A TUM point cloud also needs matching cloud files beside the video and metadata. |
| A saved run cannot be opened | Confirm the recording still exists on this server. The library accepts up to 600 frames and 8,000,000 bytes per snapshot. |

Return to [Studio](studio.md) or the [handbook home](index.mdx).

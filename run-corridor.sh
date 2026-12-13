#!/bin/sh
set -eu
cd "$(dirname "$0")"
set --
for pkg in robotics-core robotics-sim robotics-viz robotics-bench perception-lab prediction-lab reasoning-lab motion-planning-lab control-lab; do
    set -- "$@" --with "../$pkg"
done
uv run --locked "$@" python examples/corridor.py
uv run --locked "$@" rerun rrd verify reports/corridor.rrd

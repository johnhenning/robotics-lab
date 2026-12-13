#!/bin/sh
set -eu
cd "$(dirname "$0")"
policy=${1:-edf}
case "$policy" in edf|fixed) ;; *) echo "Expected edf or fixed" >&2;exit 2;;esac
set --
for pkg in robotics-runtime robotics-core robotics-sim robotics-viz robotics-bench perception-lab prediction-lab reasoning-lab motion-planning-lab control-lab; do
    set -- "$@" --with "../$pkg"
done
mkdir -p reports
out=$(mktemp -d "reports/$policy.XXXXXX")/traces
echo "$out"
uv run --locked "$@" python examples/scheduled.py "$out" --policy "$policy"
uv run --locked "$@" rerun rrd verify "$out"/*.rrd

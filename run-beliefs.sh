#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p reports
out=$(mktemp -d reports/belief.XXXXXX)
echo "$out"
if [ "$#" = 0 ]; then
    set -- ../robotics-core/native
fi
wheel=$1
set -- --with "$wheel"
for pkg in robotics-core robotics-belief robotics-sim robotics-viz perception-lab prediction-lab; do
    set -- "$@" --with-editable "../$pkg"
done
RERUN_STRICT=1 uv run --locked "$@" python examples/beliefs.py "$out"
uv run --locked "$@" rerun rrd verify "$out"/*.rrd

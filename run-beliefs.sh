#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p reports
out=$(mktemp -d reports/belief.XXXXXX)
echo "$out"
if [ "$#" -gt 0 ]; then
    export ROBOTICS_TRANSPORT="$1"
fi
RERUN_STRICT=1 sh stack/launch.sh beliefs python examples/beliefs.py "$out"
exec sh stack/launch.sh beliefs rerun rrd verify "$out"/*.rrd

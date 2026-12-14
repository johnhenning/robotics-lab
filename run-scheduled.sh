#!/bin/sh
set -eu
cd "$(dirname "$0")"
policy=${1:-edf}
case "$policy" in edf|fixed) ;; *) echo "Expected edf or fixed" >&2;exit 2;;esac
mkdir -p reports
out=$(mktemp -d "reports/$policy.XXXXXX")/traces
echo "$out"
sh stack/launch.sh scheduled python examples/scheduled.py "$out" --policy "$policy"
exec sh stack/launch.sh scheduled rerun rrd verify "$out"/*.rrd

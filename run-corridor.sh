#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p reports
sh stack/launch.sh corridor python examples/corridor.py
exec sh stack/launch.sh corridor rerun rrd verify reports/corridor.rrd

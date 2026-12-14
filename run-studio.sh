#!/bin/sh
set -eu
cd "$(dirname "$0")"
exec sh stack/launch.sh studio python examples/studio.py "$@"

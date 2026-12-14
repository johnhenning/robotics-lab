#!/bin/sh
set -eu
cd "$(dirname "$0")"
exec sh stack/launch.sh navigation python examples/navigation.py "$@"

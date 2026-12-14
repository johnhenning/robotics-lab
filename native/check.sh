#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
exec sh stack/launch.sh headers python native/check.py

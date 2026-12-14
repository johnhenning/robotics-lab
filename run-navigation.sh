#!/bin/sh
# Compatibility entry point for existing checkouts.
set -eu
cd "$(dirname "$0")"
exec uv run --locked robolab navigation "$@"

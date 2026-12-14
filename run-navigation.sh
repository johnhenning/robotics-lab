#!/bin/sh
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
uv run --locked --with ../robotics-core/native --with ../robotics-runtime \
 --with ../robotics-core --with ../robotics-sim --with ../robotics-belief \
 --with ../perception-lab --with ../prediction-lab --with ../reasoning-lab \
 --with ../control-lab --with ../motion-planning-lab python examples/navigation.py "$@"

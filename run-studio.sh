#!/bin/sh
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
uv run --locked --with "${ROBOTICS_TRANSPORT:-../robotics-core/native}" \
 --with ../robotics-core --with ../robotics-sim --with ../robotics-belief \
 --with ../perception-lab --with ../prediction-lab --with ../reasoning-lab \
 --with ../control-lab --with ../motion-planning-lab --with ../robotics-viz --with ../robotics-runtime --with ../robotics-bench \
 python examples/studio.py "$@"

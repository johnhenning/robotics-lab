#!/bin/sh
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
if [ -f ../robotics-safety/pyproject.toml ]; then
  set -- --with-editable ../robotics-safety python examples/navigation.py "$@"
else
  set -- python examples/navigation.py "$@"
fi
uv run --locked --with ./native --with ../robotics-core/native --with ../robotics-runtime \
 --with ../robotics-core --with ../robotics-sim --with ../robotics-belief \
 --with ../perception-lab --with ../prediction-lab --with-editable ../reasoning-lab \
 --with ../control-lab --with ../motion-planning-lab "$@"

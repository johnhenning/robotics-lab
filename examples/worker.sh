#!/bin/sh
# Install beside worker.py, navigation.py, warehouse_components.py, policies.py,
# search_gaits.py and gaits.json. Build both native wheels for the SSH host.
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
exec .venv/bin/python -u worker.py

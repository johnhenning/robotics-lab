#!/bin/sh
# Install beside worker.py, navigation.py, warehouse_components.py and policies.py on the SSH host.
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
exec .venv/bin/python -u worker.py

#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
PYTHON_REEL=${PYTHON_REEL:-$ROOT/.venv-reel/bin/python}
[[ -x "$PYTHON_REEL" ]] || { echo "Executer bash installer_reel.sh";exit 1; }
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec "$PYTHON_REEL" "$ROOT/reel/lancer.py" "$@"

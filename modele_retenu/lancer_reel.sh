#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
PYTHON_REEL=${PYTHON_REEL:-$ROOT/.venv-reel/bin/python}
if [[ ! -x "$PYTHON_REEL" && -x "$ROOT/../Retour_Station_Nouvel_Apprentissage_20261211/.venv-reel/bin/python" ]]; then PYTHON_REEL="$ROOT/../Retour_Station_Nouvel_Apprentissage_20261211/.venv-reel/bin/python"; fi
[[ -x "$PYTHON_REEL" ]] || { echo "Executer bash installer_reel.sh";exit 1; }
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec "$PYTHON_REEL" "$ROOT/reel/lancer.py" "$@"

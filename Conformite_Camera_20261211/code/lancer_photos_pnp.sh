#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export QT_QPA_FONTDIR="${QT_QPA_FONTDIR:-/usr/share/fonts/truetype/dejavu}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLCONFIGDIR=/tmp/mpl_conformite_pnp
PY=
for candidate in "${PYTHON_CAMERA:-$HERE/../.venv/bin/python}" "$HERE/../../.venv/bin/python" python3;do
 if "$candidate" -c 'import cv2,numpy,yaml,scipy,matplotlib' 2>/dev/null;then PY="$candidate";break;fi
done
[[ -n "$PY" ]] || { echo 'Python avec OpenCV ArUco, NumPy, SciPy, PyYAML et Matplotlib requis.';exit 1; }
POINTER="$(mktemp /tmp/conformite_pnp_session.XXXXXX)"
trap 'rm -f "$POINTER"' EXIT
"$PY" "$HERE/capturer_pnp.py" --sortie-fichier "$POINTER" "$@"
SESSION="$(cat "$POINTER")"
printf '%s\n' "$SESSION" > "$HERE/derniere_session_pnp.txt"
echo 'Calcul PnP termine. Reproduction de chaque pose dans Gazebo...'
PYTHON_CAMERA="$PY" bash "$HERE/reproduire.sh" "$SESSION"
echo "Images comparees : $SESSION/planche_comparaison.jpg"
echo "Erreurs des quatre coins : $SESSION/erreurs_coins.csv"

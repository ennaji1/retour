#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
CONTAINER=${CONTAINER:-ewslni_gpu}
REMOTE=/tmp/nouvel_apprentissage_20261212
RUN=${RUN_NAME:-gazebo_$(date -u +%Y%m%dT%H%M%SZ)}
MODEL=${MODEL_PATH:-modeles/manoeuvres_base_v2/modele_numpy.npz}
[[ -f "$ROOT/$MODEL" ]] || { echo "Poids absents : $MODEL";exit 1; }

python3 - "$ROOT" <<'PY_CHECK'
import sys,json,hashlib
from pathlib import Path
root=Path(sys.argv[1]);cfg=json.loads((root/'selection.json').read_text())
for name,expected in cfg['empreintes'].items():
 actual=hashlib.sha256((root/name).read_bytes()).hexdigest()
 if actual!=expected:raise SystemExit('Fichier different de la selection validee : '+name)
print('Selection verifiee : '+cfg['modele'],flush=True)
PY_CHECK

docker exec "$CONTAINER" mkdir -p "$REMOTE"
docker cp "$ROOT/." "$CONTAINER:$REMOTE/" >/dev/null
STATUS=0
docker exec -e DISPLAY="${DISPLAY:-:0}" -e LIBGL_ALWAYS_SOFTWARE=1 -e ALSOFT_DRIVERS=null "$CONTAINER" bash "$REMOTE/simulation/interne.sh" --mode hybride --modele "$MODEL" --sortie "$RUN" "$@" || STATUS=$?
docker cp "$CONTAINER:$REMOTE/donnees/$RUN" "$ROOT/donnees/" >/dev/null || true
exit "$STATUS"

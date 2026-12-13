#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
CONTAINER=${CONTAINER:-ewslni_gpu}
REMOTE=/tmp/retour_vitesse_constante_20261212
RUN=${RUN_NAME:-gazebo_$(date -u +%Y%m%dT%H%M%SZ)}
MODEL=${MODEL_PATH:-modeles/avance25_arret20_v2/modele_numpy.npz}
[[ -f "$ROOT/$MODEL" ]] || { echo "Modele absent : $MODEL"; exit 1; }
docker exec "$CONTAINER" mkdir -p "$REMOTE"
# Copie du contenu, sans sous-dossier supplementaire.
docker cp "$ROOT/." "$CONTAINER:$REMOTE/" >/dev/null
STATUS=0
docker exec -e DISPLAY="${DISPLAY:-:0}" -e LIBGL_ALWAYS_SOFTWARE=1 -e ALSOFT_DRIVERS=null "$CONTAINER" bash "$REMOTE/simulation/interne.sh" --mode hybride --modele "$MODEL" --tolerance-px 20 --sortie "$RUN" "$@" || STATUS=$?
docker cp "$CONTAINER:$REMOTE/donnees/$RUN" "$ROOT/donnees/" >/dev/null || true
exit "$STATUS"

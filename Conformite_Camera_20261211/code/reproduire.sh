#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SESSION="${1:-$(cat "$HERE/derniere_session.txt")}"
SESSION="$(realpath "$SESSION")"
PY=
for candidate in "${PYTHON_CAMERA:-$HERE/../.venv/bin/python}" "$HERE/../../.venv/bin/python" python3; do
 if "$candidate" -c 'import cv2,numpy,yaml,matplotlib' 2>/dev/null; then PY="$candidate";break;fi
done
[[ -n "$PY" ]] || { echo 'Python avec OpenCV/NumPy/PyYAML/Matplotlib requis.';exit 1; }
"$PY" "$HERE/preparer.py" "$SESSION"
mkdir -p "$SESSION/runtime"
cp "$HERE/vision.py" "$HERE/rendre_gazebo.py" "$HERE/interne.sh" "$SESSION/runtime/"
if [[ -f /opt/ros/humble/setup.bash ]]; then
 bash "$HERE/interne.sh" "$SESSION"
else
 CONTAINER="${GAZEBO_CONTAINER:-ewslni_gpu}"
 REMOTE="/tmp/conformite_camera_$(basename "$SESSION")"
 if command -v xhost >/dev/null && [[ -n "${DISPLAY:-}" ]];then xhost +si:localuser:root >/dev/null;fi
 docker exec "$CONTAINER" mkdir -p "$REMOTE"
 docker cp "$SESSION/." "$CONTAINER:$REMOTE/"
 docker exec -e "DISPLAY=${DISPLAY:-:0}" -e LIBGL_ALWAYS_SOFTWARE=1 -e ALSOFT_DRIVERS=null "$CONTAINER" bash "$REMOTE/runtime/interne.sh" "$REMOTE"
 for name in gazebo rendus.json camera_info_gazebo.json intrinseques_rendu.json gazebo.log;do docker cp "$CONTAINER:$REMOTE/$name" "$SESSION/" >/dev/null;done
fi
"$PY" "$HERE/comparer.py" "$SESSION"
echo "Comparaison : $SESSION/graphiques_correspondance.png"

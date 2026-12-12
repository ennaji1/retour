#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export QT_QPA_FONTDIR=/usr/share/fonts/truetype/dejavu OPENBLAS_NUM_THREADS=1
for py in "${PYTHON_CAMERA:-$PWD/.venv/bin/python}" /home/soufiane/robot_ws/ArUco_Docking/.venv/bin/python python3;do
 if "$py" -c 'import cv2,numpy,yaml' 2>/dev/null;then exec "$py" capturer_pose_finale.py "$@";fi
done
exit 1

#!/usr/bin/env bash
set -euo pipefail
docker exec "${CONTAINER:-ewslni_gpu}" python3 -m pip install --no-deps --target /tmp/retour_opencv_410 opencv-contrib-python-headless==4.10.0.84

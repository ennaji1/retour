#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
CONTAINER=${CONTAINER:-ewslni_gpu}
REMOTE=/tmp/vue_camera_retour_station.py
VIDEO=/tmp/vue_camera_retour_station.mp4
docker cp "$ROOT/simulation/vue_camera.py" "$CONTAINER:$REMOTE" >/dev/null
STATUS=0
docker exec -e DISPLAY="${DISPLAY:-:0}" -e LIBGL_ALWAYS_SOFTWARE=1 "$CONTAINER" bash -c 'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1; unset PYTHONPATH; source /opt/ros/humble/setup.bash; /usr/bin/python3 /tmp/vue_camera_retour_station.py --video /tmp/vue_camera_retour_station.mp4 "$@"' bash "$@" || STATUS=$?
mkdir -p "$ROOT/medias"
docker cp "$CONTAINER:$VIDEO" "$ROOT/medias/camera_gazebo_$(date -u +%Y%m%dT%H%M%SZ).mp4" >/dev/null || true
exit "$STATUS"

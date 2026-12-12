#!/usr/bin/env bash
set -eo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://127.0.0.1:11497
export GAZEBO_MODEL_PATH="$ROOT/simulation/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=/tmp/retour_opencv_410${PYTHONPATH:+:$PYTHONPATH}
/usr/bin/python3 -c 'import cv2; assert cv2.__version__ == "4.10.0", "Executer installer_vision_gazebo.sh"'
exec 9>/tmp/nouveau_modele_20261212.lock
flock -n 9 || exit 1
gzserver "$ROOT/simulation/robot.world" -slibgazebo_ros_init.so -slibgazebo_ros_factory.so >"$ROOT/simulation/gazebo.log" 2>&1 &
SERVER=$!
cleanup(){ kill -INT "$SERVER" 2>/dev/null || true;for i in {1..15};do kill -0 "$SERVER" 2>/dev/null || break;sleep .2;done;kill -TERM "$SERVER" 2>/dev/null || true; }
trap cleanup EXIT
trap 'exit 130' INT TERM
/usr/bin/python3 "$ROOT/simulation/evaluer.py" "$@"

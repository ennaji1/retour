#!/usr/bin/env bash
set -eo pipefail
SESSION="$1"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://127.0.0.1:11496
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec 9>/tmp/conformite_camera_mesuree.lock
flock -n 9 || { echo 'Une reproduction est deja ouverte.';exit 1; }
gzserver "$SESSION/verification.world" -slibgazebo_ros_init.so -slibgazebo_ros_factory.so > "$SESSION/gazebo.log" 2>&1 &
SERVER=$!
cleanup(){
 kill -INT "$SERVER" 2>/dev/null || true
 for attempt in {1..15};do kill -0 "$SERVER" 2>/dev/null || break;sleep .2;done
 if kill -0 "$SERVER" 2>/dev/null;then kill -TERM "$SERVER" 2>/dev/null || true;sleep .3;fi
 if kill -0 "$SERVER" 2>/dev/null;then kill -KILL "$SERVER" 2>/dev/null || true;fi
 wait "$SERVER" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
/usr/bin/python3 "$SESSION/runtime/rendre_gazebo.py" "$SESSION"

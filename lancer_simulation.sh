#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
solution="${1:-neuronal}"
if [[ "$solution" == neuronal ]]; then
 ROOT="$PWD/solutions/neuronal"
 exec bash "$ROOT/simulation/interne.sh" --mode hybride --modele modeles/manoeuvres_base_v2/modele_numpy.npz --sortie "reexecution_$(date -u +%Y%m%dT%H%M%SZ)" --episodes "${2:-30}" --seed "${3:-121234}"
fi
case "$solution" in neuronal) domain=91; master=11491;; distance) domain=92; master=11492;; *) echo "Utilisation : bash lancer_simulation.sh neuronal|distance [nombre_episodes]"; exit 2;; esac
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI="http://127.0.0.1:$master" OPENBLAS_NUM_THREADS=1
folder="$PWD/solutions/$solution"
mkdir -p "$folder/donnees/reexecutions"
gzserver "$folder/simulation/plateforme.world" -slibgazebo_ros_init.so -slibgazebo_ros_factory.so > "$folder/donnees/reexecutions/serveur.log" 2>&1 &
server_pid=$!
cleanup() { kill -INT "$server_pid" 2>/dev/null || true; }
trap cleanup EXIT
trap 'exit 130' INT TERM
sleep 3
if ! kill -0 "$server_pid" 2>/dev/null; then cat "$folder/donnees/reexecutions/serveur.log"; exit 1; fi
python3 "$folder/simulation/produire_vues.py" --solution "$solution" --episodes "${2:-4}"

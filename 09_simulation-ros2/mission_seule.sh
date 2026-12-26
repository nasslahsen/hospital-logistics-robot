#!/bin/bash
# Lance seulement la mission sur une simulation deja demarree
# (simulation.launch.py en cours), puis copie les resultats.
# Usage (dans Ubuntu) : bash mission_seule.sh [essai]
ESSAI=${1:-nominal}
ICI="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
SORTIE=/tmp/mission_$ESSAI
mkdir -p $SORTIE
echo "processus restants : $(ps -eo cmd | grep -c '[m]ission.py')"
echo "gazebo : $(ps -eo cmd | grep -c '[g]z sim -r')"
timeout 1500 python3 "$ICI/robot_logistique_sim/scripts/mission.py" $SORTIE 2>&1 | grep -vE "RTPS_TRANSPORT_SHM|open_and_lock_file"
mkdir -p "$ICI/resultats/$ESSAI"
cp -r $SORTIE/. "$ICI/resultats/$ESSAI/"
cp /tmp/simulation.log "$ICI/resultats/$ESSAI/simulation.log"
cat "$ICI/resultats/$ESSAI/bilan.txt"

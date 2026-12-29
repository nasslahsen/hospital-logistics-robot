#!/bin/bash
# Construit le paquet, lance la simulation (sans fenetre), execute la mission
# et copie les resultats dans 09_simulation-ros2/resultats/<essai>/.
# Usage (dans Ubuntu) : bash lancer_mission.sh [essai] [gui] [erreur_rayon] [script] [arguments du script]
#   ex. campagne : bash lancer_mission.sh campagne_porte false 0.0 essais.py porte 10
#   erreur_rayon : 0.01 = roue droite 1 % plus grande que pour l'odometrie
set -e
# Installation de ROS 2 : /opt/ros/jazzy, ou un autre prefixe (ex. environnement conda RoboStack)
ROS_PREFIXE=${ROS_PREFIXE:-/opt/ros/jazzy}
ESSAI=${1:-nominal}
GUI=${2:-false}
ERR=${3:-0.0}
SCRIPT=${4:-mission.py}
DUREE_MAX=${DUREE_MAX:-1800}      # temps reel, en secondes
ICI="$(cd "$(dirname "$0")" && pwd)"

# Une seule simulation a la fois : deux Gazebo publient deux horloges et le
# temps simule "revient en arriere" (Nav2 vide alors ses transformations).
nettoyer() {
  pkill -INT -f "ros2 launch robot_logistique_sim" 2>/dev/null || true
  sleep 3
  pkill -9 -f "gz sim" 2>/dev/null || true
  pkill -f "$ROS_PREFIXE/lib/" 2>/dev/null || true
  pkill -9 -f "scripts/(mission|essais).py" 2>/dev/null || true
  pkill -9 -f "robot_logistique_sim/garde_personne.py" 2>/dev/null || true
  sleep 2
  # verrous FastDDS laisses par les processus tues : sinon ROS ne voit plus les sujets
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}
nettoyer
trap nettoyer EXIT
WS=~/ros2_ws
source $ROS_PREFIXE/setup.bash
mkdir -p $WS/src
ln -sfn "$ICI/robot_logistique_sim" $WS/src/robot_logistique_sim
python3 "$ICI/robot_logistique_sim/scripts/regler_nav2.py" \
  $ROS_PREFIXE/share/nav2_bringup/params/nav2_params.yaml "$ICI/robot_logistique_sim/config/nav2_params.yaml"
cd $WS && colcon build --symlink-install --packages-select robot_logistique_sim > /tmp/colcon.log 2>&1 || { tail -20 /tmp/colcon.log; exit 1; }
source $WS/install/setup.bash
# Rendu des capteurs sur le processeur (llvmpipe) : mesure sur 3 min, environ
# 0,25 x temps reel, contre 0,03 x avec le GPU Intel via D3D12 (relecture lente)
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=${LP_NUM_THREADS:-8}
ros2 launch robot_logistique_sim simulation.launch.py gui:=$GUI partie:=sim erreur_rayon:=$ERR > /tmp/simulation.log 2>&1 &
SIM=$!
# Nav2 seulement quand l'odometrie arrive (premier rendu des capteurs : 1 a 2 min)
for i in $(seq 1 60); do
  timeout 10 ros2 topic echo --once /odom > /dev/null 2>&1 && break
  sleep 5
done
echo "odometrie disponible apres ~$((i * 15)) s ; demarrage de Nav2"
ros2 launch robot_logistique_sim simulation.launch.py partie:=nav > /tmp/navigation.log 2>&1 &
NAV=$!
# Filtre de vitesse des zones de soins : actif si son gestionnaire l'annonce
for i in $(seq 1 40); do grep -aq "lifecycle_manager_filtres.*Managed nodes are active" /tmp/navigation.log && break; sleep 3; done
echo "filtre de vitesse : $(grep -aq 'lifecycle_manager_filtres.*Managed nodes are active' /tmp/navigation.log && echo actif || echo INACTIF)"
# Sans filtre, le robot roule a 1 m/s dans les zones de soins (essai 32) : pas de mission
if ! grep -aq 'lifecycle_manager_filtres.*Managed nodes are active' /tmp/navigation.log; then
  echo "filtre de vitesse absent : mission non lancee, relancer le script"
  exit 2
fi
SORTIE=/tmp/mission_$ESSAI
mkdir -p $SORTIE
timeout $DUREE_MAX python3 "$ICI/robot_logistique_sim/scripts/$SCRIPT" $SORTIE --sans-film "${@:5}" || echo "mission interrompue"
mkdir -p "$ICI/resultats/$ESSAI"
cp -r $SORTIE/. "$ICI/resultats/$ESSAI/" 2>/dev/null || true
cp /tmp/simulation.log /tmp/navigation.log "$ICI/resultats/$ESSAI/"
kill -INT $NAV $SIM 2>/dev/null || true
sleep 5
cat "$ICI/resultats/$ESSAI/bilan.txt" 2>/dev/null || true

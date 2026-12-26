#!/bin/bash
# Simulation en direct, avec les fenetres Gazebo et RViz (WSLg sous Windows 11).
#   bash lancer_interactif.sh            -> on envoie soi-meme le robot (bouton
#                                           "Nav2 Goal" de RViz, puis clic-glisser
#                                           sur la carte)
#   bash lancer_interactif.sh mission    -> la mission complete se deroule seule
#                                           (porte ouverte par le bras), en temps reel
# Monde kenitra_direct.sdf : temps reel (1 x), murs coupes a 1,2 m.
MODE=${1:-libre}
ICI="$(cd "$(dirname "$0")" && pwd)"
nettoyer() {
  pkill -INT -f "ros2 launch robot_logistique_sim" 2>/dev/null || true
  sleep 3
  pkill -9 -f "gz sim" 2>/dev/null || true
  pkill -f "/opt/ros/jazzy/lib/" 2>/dev/null || true
  pkill -9 -f "scripts/mission.py" 2>/dev/null || true
  sleep 2
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}
nettoyer
trap nettoyer EXIT
source /opt/ros/jazzy/setup.bash
WS=~/ros2_ws
mkdir -p $WS/src
ln -sfn "$ICI/robot_logistique_sim" $WS/src/robot_logistique_sim
# reglages Nav2 pour le temps reel (lisseur de vitesse a 1 x)
python3 "$ICI/robot_logistique_sim/scripts/regler_nav2.py" \
  /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml "$ICI/robot_logistique_sim/config/nav2_params_direct.yaml" 1.0
cd $WS && colcon build --symlink-install --packages-select robot_logistique_sim > /tmp/colcon.log 2>&1 || { tail -20 /tmp/colcon.log; exit 1; }
source $WS/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=8
echo "Ouverture de Gazebo (1 a 2 min pour le premier rendu)..."
ros2 launch robot_logistique_sim simulation.launch.py gui:=true partie:=sim monde:=kenitra_direct.sdf > /tmp/simulation.log 2>&1 &
for i in $(seq 1 60); do
  timeout 10 ros2 topic echo --once /odom > /dev/null 2>&1 && break
  sleep 5
done
echo "Demarrage de Nav2 et de RViz..."
ros2 launch robot_logistique_sim simulation.launch.py partie:=nav rviz:=true params:=nav2_params_direct.yaml > /tmp/navigation.log 2>&1 &
for i in $(seq 1 40); do grep -aq "lifecycle_manager_filtres.*Managed nodes are active" /tmp/navigation.log && break; sleep 3; done
if [ "$MODE" = mission ]; then
  echo "Mission en cours (salle d'accouchement -> laboratoire)..."
  python3 "$ICI/robot_logistique_sim/scripts/mission.py" /tmp/mission_direct --sans-film
  echo "Mission terminee ; fermer les fenetres ou Ctrl+C pour tout arreter."
else
  cat <<'AIDE'
Pret. Dans RViz :
  1. bouton "Nav2 Goal" (barre du haut)
  2. clic sur la carte a l'endroit voulu, glisser pour l'orientation
Le robot y va seul (zones lentes, obstacles). La porte du laboratoire reste
fermee : pour la voir ouverte par le bras, relancer avec "mission".
Dans Gazebo : clic droit sur un objet -> deplacer, ou ajouter une boite
(barre du haut) devant le robot pour le voir contourner.
Ctrl+C ici pour tout arreter.
AIDE
fi
wait

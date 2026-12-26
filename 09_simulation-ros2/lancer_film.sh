#!/bin/bash
# Film rejoue d'une mission (voir robot_logistique_sim/scripts/rejouer.py).
# Usage (dans Ubuntu) : bash lancer_film.sh [essai] [images_par_seconde]
ESSAI=${1:-nominal}
FPS=${2:-25}
ICI="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
nettoyer() {
  pkill -INT -f "ros2 launch robot_logistique_sim" 2>/dev/null || true
  sleep 3
  pkill -9 -f "gz sim" 2>/dev/null || true
  pkill -f "/opt/ros/jazzy/lib/" 2>/dev/null || true
  sleep 2
  # verrous FastDDS laisses par les processus tues : sinon ROS ne voit plus les sujets
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}
nettoyer
trap nettoyer EXIT
cd ~/ros2_ws && colcon build --symlink-install --packages-select robot_logistique_sim > /tmp/colcon.log 2>&1 || { tail -20 /tmp/colcon.log; exit 1; }
source ~/ros2_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=12
ros2 launch robot_logistique_sim simulation.launch.py partie:=sim monde:=kenitra_film.sdf > /tmp/film.log 2>&1 &
python3 "$ICI/robot_logistique_sim/scripts/rejouer.py" "$ICI/resultats/$ESSAI" $FPS

#!/bin/bash
# Controle lidar / carte a quelques poses (voir robot_logistique_sim/scripts/verifier_scan.py)
ICI="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
pkill -9 -f "gz sim" 2>/dev/null; pkill -f "/opt/ros/jazzy/lib/" 2>/dev/null; pkill -9 -f "scripts/mission.py" 2>/dev/null; sleep 2; rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
cd ~/ros2_ws && colcon build --symlink-install --packages-select robot_logistique_sim > /tmp/colcon.log 2>&1
source ~/ros2_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch robot_logistique_sim simulation.launch.py partie:=sim > /tmp/verif.log 2>&1 &
for i in $(seq 1 60); do timeout 10 ros2 topic echo --once /odom > /dev/null 2>&1 && break; sleep 5; done
mkdir -p "$ICI/resultats/controle_lidar"
for p in "40.1 6.0 -90" "40.1 9.0 -90" "33.0 16.5 0" "29.0 23.0 -45"; do
  set -- $p
  python3 "$ICI/robot_logistique_sim/scripts/verifier_scan.py" $1 $2 $3 "$ICI/resultats/controle_lidar/scan_$1_$2.png" 2>&1 | grep -vE "RTPS|open_and_lock"
done
pkill -INT -f "ros2 launch robot_logistique_sim"; sleep 3; pkill -9 -f "gz sim"; pkill -f "/opt/ros/jazzy/lib/"

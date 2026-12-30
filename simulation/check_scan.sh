#!/bin/bash
# Compares the lidar with the map at a few poses (see hospital_robot_sim/scripts/check_scan.py)
HERE="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
pkill -9 -f "gz sim" 2>/dev/null; pkill -f "/opt/ros/jazzy/lib/" 2>/dev/null; pkill -9 -f "scripts/mission.py" 2>/dev/null; sleep 2; rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
cd ~/ros2_ws && colcon build --symlink-install --packages-select hospital_robot_sim > /tmp/colcon.log 2>&1
source ~/ros2_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch hospital_robot_sim simulation.launch.py part:=sim > /tmp/check_scan.log 2>&1 &
for i in $(seq 1 60); do timeout 10 ros2 topic echo --once /odom > /dev/null 2>&1 && break; sleep 5; done
mkdir -p "$HERE/results/lidar_check"
for p in "40.1 6.0 -90" "40.1 9.0 -90" "33.0 16.5 0" "29.0 23.0 -45"; do
  set -- $p
  python3 "$HERE/hospital_robot_sim/scripts/check_scan.py" $1 $2 $3 "$HERE/results/lidar_check/scan_$1_$2.png" 2>&1 | grep -vE "RTPS|open_and_lock"
done
pkill -INT -f "ros2 launch hospital_robot_sim"; sleep 3; pkill -9 -f "gz sim"; pkill -f "/opt/ros/jazzy/lib/"

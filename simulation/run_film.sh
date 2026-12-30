#!/bin/bash
# Replayed film of a mission (see hospital_robot_sim/scripts/replay.py).
# Usage (in Ubuntu): bash run_film.sh [run] [frames_per_second]
RUN=${1:-nominal}
FPS=${2:-25}
HERE="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
cleanup() {
  pkill -INT -f "ros2 launch hospital_robot_sim" 2>/dev/null || true
  sleep 3
  pkill -9 -f "gz sim" 2>/dev/null || true
  pkill -f "/opt/ros/jazzy/lib/" 2>/dev/null || true
  sleep 2
  # FastDDS locks left by the killed processes: otherwise ROS no longer sees the topics
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}
cleanup
trap cleanup EXIT
cd ~/ros2_ws && colcon build --symlink-install --packages-select hospital_robot_sim > /tmp/colcon.log 2>&1 || { tail -20 /tmp/colcon.log; exit 1; }
source ~/ros2_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=12
ros2 launch hospital_robot_sim simulation.launch.py part:=sim world:=kenitra_film.sdf > /tmp/film.log 2>&1 &
python3 "$HERE/hospital_robot_sim/scripts/replay.py" "$HERE/results/$RUN" $FPS

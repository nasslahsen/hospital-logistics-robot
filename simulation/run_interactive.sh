#!/bin/bash
# Live simulation, with the Gazebo and RViz windows (WSLg on Windows 11).
#   bash run_interactive.sh            -> you send the robot yourself ("Nav2 Goal"
#                                         button in RViz, then click and drag on the map)
#   bash run_interactive.sh mission    -> the whole mission runs by itself
#                                         (the arm opens the door)
# World kenitra_live.sdf: real time (1 x), walls cut at 1.2 m.
MODE=${1:-free}
HERE="$(cd "$(dirname "$0")" && pwd)"
cleanup() {
  pkill -INT -f "ros2 launch hospital_robot_sim" 2>/dev/null || true
  sleep 3
  pkill -9 -f "gz sim" 2>/dev/null || true
  pkill -f "/opt/ros/jazzy/lib/" 2>/dev/null || true
  pkill -9 -f "scripts/mission.py" 2>/dev/null || true
  sleep 2
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}
cleanup
trap cleanup EXIT
source /opt/ros/jazzy/setup.bash
WS=~/ros2_ws
mkdir -p $WS/src
ln -sfn "$HERE/hospital_robot_sim" $WS/src/hospital_robot_sim
# Nav2 settings for real time (velocity smoother at 1 x)
python3 "$HERE/hospital_robot_sim/scripts/configure_nav2.py" \
  /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml "$HERE/hospital_robot_sim/config/nav2_params_live.yaml" 1.0
cd $WS && colcon build --symlink-install --packages-select hospital_robot_sim > /tmp/colcon.log 2>&1 || { tail -20 /tmp/colcon.log; exit 1; }
source $WS/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=8
echo "Opening Gazebo (1 to 2 min for the first rendering)..."
ros2 launch hospital_robot_sim simulation.launch.py gui:=true part:=sim world:=kenitra_live.sdf > /tmp/simulation.log 2>&1 &
for i in $(seq 1 60); do
  timeout 10 ros2 topic echo --once /odom > /dev/null 2>&1 && break
  sleep 5
done
echo "Starting Nav2 and RViz..."
ros2 launch hospital_robot_sim simulation.launch.py part:=nav rviz:=true params:=nav2_params_live.yaml > /tmp/navigation.log 2>&1 &
for i in $(seq 1 40); do grep -aq "lifecycle_manager_filters.*Managed nodes are active" /tmp/navigation.log && break; sleep 3; done
if [ "$MODE" = mission ]; then
  echo "Mission running (delivery room -> laboratory)..."
  python3 "$HERE/hospital_robot_sim/scripts/mission.py" /tmp/mission_live --no-film
  echo "Mission finished. Close the windows or press Ctrl+C to stop everything."
else
  cat <<'HELP'
Ready. In RViz:
  1. "Nav2 Goal" button (top bar)
  2. click on the map where you want the robot, and drag to set its heading
The robot goes there by itself (slow zones, obstacles). The laboratory door stays
closed: to see the arm open it, start again with "mission".
In Gazebo: right click on an object -> move, or add a box
(top bar) in front of the robot to see it drive around.
Ctrl+C here to stop everything.
HELP
fi
wait

#!/bin/bash
# Builds the package, starts the simulation (without a window), runs the mission
# and copies the results to simulation/results/<run>/.
# Usage (in Ubuntu): bash run_mission.sh [run] [gui] [radius_error] [script] [arguments of the script]
#   test series, for example: bash run_mission.sh my_doors false 0.0 trials.py door 10
#   radius_error: 0.01 = right wheel 1 % larger than odometry thinks
set -e
# ROS 2 installation: /opt/ros/jazzy, or another prefix (a RoboStack conda environment, for example)
ROS_PREFIX=${ROS_PREFIX:-/opt/ros/jazzy}
RUN=${1:-nominal}
GUI=${2:-false}
RADIUS_ERROR=${3:-0.0}
SCRIPT=${4:-mission.py}
MAX_TIME=${MAX_TIME:-1800}      # real time, in seconds
HERE="$(cd "$(dirname "$0")" && pwd)"

# One simulation at a time: two Gazebos publish two clocks and simulated
# time "jumps back" (Nav2 then clears its transforms).
cleanup() {
  pkill -INT -f "ros2 launch hospital_robot_sim" 2>/dev/null || true
  sleep 3
  pkill -9 -f "gz sim" 2>/dev/null || true
  pkill -f "$ROS_PREFIX/lib/" 2>/dev/null || true
  pkill -9 -f "scripts/(mission|trials).py" 2>/dev/null || true
  pkill -9 -f "hospital_robot_sim/person_guard.py" 2>/dev/null || true
  sleep 2
  # FastDDS locks left by the killed processes: otherwise ROS no longer sees the topics
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}
cleanup
trap cleanup EXIT
WS=~/ros2_ws
source $ROS_PREFIX/setup.bash
mkdir -p $WS/src
ln -sfn "$HERE/hospital_robot_sim" $WS/src/hospital_robot_sim
python3 "$HERE/hospital_robot_sim/scripts/configure_nav2.py" \
  $ROS_PREFIX/share/nav2_bringup/params/nav2_params.yaml "$HERE/hospital_robot_sim/config/nav2_params.yaml"
cd $WS && colcon build --symlink-install --packages-select hospital_robot_sim > /tmp/colcon.log 2>&1 || { tail -20 /tmp/colcon.log; exit 1; }
source $WS/install/setup.bash
# Sensors rendered on the processor (llvmpipe): measured over 3 min, about
# 0.25 x real time, against 0.03 x with the Intel GPU through D3D12 (slow readback)
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=${LP_NUM_THREADS:-8}
ros2 launch hospital_robot_sim simulation.launch.py gui:=$GUI part:=sim radius_error:=$RADIUS_ERROR > /tmp/simulation.log 2>&1 &
SIM=$!
# Nav2 only once odometry arrives (first rendering of the sensors: 1 to 2 min)
for i in $(seq 1 60); do
  timeout 10 ros2 topic echo --once /odom > /dev/null 2>&1 && break
  sleep 5
done
echo "odometry available after ~$((i * 15)) s; starting Nav2"
ros2 launch hospital_robot_sim simulation.launch.py part:=nav > /tmp/navigation.log 2>&1 &
NAV=$!
# Speed filter of the care areas: active once its manager says so
for i in $(seq 1 40); do grep -aq "lifecycle_manager_filters.*Managed nodes are active" /tmp/navigation.log && break; sleep 3; done
echo "speed filter: $(grep -aq 'lifecycle_manager_filters.*Managed nodes are active' /tmp/navigation.log && echo active || echo INACTIVE)"
# Without the filter, the robot drives at 1 m/s in the care areas (run 32): no mission
if ! grep -aq 'lifecycle_manager_filters.*Managed nodes are active' /tmp/navigation.log; then
  echo "no speed filter: mission not started, run the script again"
  exit 2
fi
OUTPUT=/tmp/mission_$RUN
mkdir -p $OUTPUT
timeout $MAX_TIME python3 "$HERE/hospital_robot_sim/scripts/$SCRIPT" $OUTPUT --no-film "${@:5}" || echo "mission interrupted"
mkdir -p "$HERE/results/$RUN"
cp -r $OUTPUT/. "$HERE/results/$RUN/" 2>/dev/null || true
cp /tmp/simulation.log /tmp/navigation.log "$HERE/results/$RUN/"
kill -INT $NAV $SIM 2>/dev/null || true
sleep 5
cat "$HERE/results/$RUN/summary.txt" 2>/dev/null || true

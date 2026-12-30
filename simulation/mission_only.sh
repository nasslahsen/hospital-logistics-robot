#!/bin/bash
# Starts only the mission on a simulation that is already running
# (simulation.launch.py), then copies the results.
# Usage (in Ubuntu): bash mission_only.sh [run]
RUN=${1:-nominal}
HERE="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
OUTPUT=/tmp/mission_$RUN
mkdir -p $OUTPUT
echo "processes left: $(ps -eo cmd | grep -c '[m]ission.py')"
echo "gazebo: $(ps -eo cmd | grep -c '[g]z sim -r')"
timeout 1500 python3 "$HERE/hospital_robot_sim/scripts/mission.py" $OUTPUT 2>&1 | grep -vE "RTPS_TRANSPORT_SHM|open_and_lock_file"
mkdir -p "$HERE/results/$RUN"
cp -r $OUTPUT/. "$HERE/results/$RUN/"
cp /tmp/simulation.log "$HERE/results/$RUN/simulation.log"
cat "$HERE/results/$RUN/summary.txt"

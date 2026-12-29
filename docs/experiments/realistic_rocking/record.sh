#!/bin/bash
# Record one pane on its own ROS master and Gazebo.
#   record.sh <out dir> <case.yaml> <case name> <wide|macro> [port] [real time factor]
source /opt/ros/noetic/setup.bash
source ~/ur5e_sim_ws/devel/setup.bash
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$(realpath -m "$1"); PORT=${5:-11751}
export DISPLAY=${DISPLAY:-:0} XAUTHORITY=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority} SVGA_VGPU10=0
export ROS_MASTER_URI=http://127.0.0.1:$PORT GAZEBO_MASTER_URI=http://127.0.0.1:$((PORT + 100))
export ROS_LOG_DIR=$OUT/log ROS_HOME=$OUT/roshome
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
rm -f "$OUT/finished"
roslaunch -p "$PORT" sim_joint_compensation rocking_sim.launch pretty_base:=true > "$OUT/sim.log" 2>&1 &
SIM=$!
until rosparam get /robot_description > /dev/null 2>&1; do sleep 1; done
python3 "$HERE/record.py" "$OUT" "$2" "$3" "$4" --real-time "${6:-0.25}" > "$OUT/record.log" 2>&1
echo "exit $?" >> "$OUT/record.log"
kill -INT $SIM; wait $SIM
echo done > "$OUT/finished"

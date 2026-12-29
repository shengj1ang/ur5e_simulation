#!/bin/bash
# Run a case file on its own ROS master and Gazebo, split over parallel
# simulators, and clean up after itself.
#   run.sh <out dir> <cases.yaml> [repeats] [parallel] [rocking_sim.launch args]
source /opt/ros/noetic/setup.bash
source ~/ur5e_sim_ws/devel/setup.bash
OUT=$(realpath -m "$1"); CASES=$(realpath "$2"); REPEATS=${3:-1}; PARALLEL=${4:-1}; shift; shift; shift; shift
export SVGA_VGPU10=0
PORT=${PORT:-11711}
mkdir -p "$OUT"
one() {
    export ROS_MASTER_URI=http://127.0.0.1:$((PORT + $1)) GAZEBO_MASTER_URI=http://127.0.0.1:$((PORT + 100 + $1))
    export ROS_LOG_DIR=$OUT/log$1 ROS_HOME=$OUT/roshome$1
    mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
    # A controller spawner now and then dies while Gazebo loads. The evaluator
    # then gives up before its first trial, and a fresh simulator is the cure.
    local try sim code
    for try in 1 2 3; do
        roslaunch -p $((PORT + $1)) sim_joint_compensation rocking_sim.launch "${@:2}" > "$OUT/sim$1.log" 2>&1 &
        sim=$!
        until rosparam get /robot_description > /dev/null 2>&1; do sleep 1; done
        rosrun sim_joint_compensation evaluate_rocking.py "$OUT" "$CASES" --repeats "$REPEATS" --part "$1/$PARALLEL" > "$OUT/run$1.log" 2>&1
        code=$?
        kill -INT $sim; wait $sim
        echo "part $1 exit $code" >> "$OUT/run$1.log"
        [ $code = 0 ] && break
        [ -f "$OUT/trials.$1.csv" ] && break
    done
}
for ((i = 0; i < PARALLEL; i++)); do one $i "$@" & sleep 4; done
wait
echo ALLDONE > "$OUT/finished"

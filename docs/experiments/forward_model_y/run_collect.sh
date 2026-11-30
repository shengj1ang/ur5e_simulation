#!/usr/bin/env bash
# Collect the Y-axis forward-model dataset in its own isolated bringup.
#
# Own ROS and Gazebo master ports, own process groups killed by group, so this
# neither joins nor orphans anything else running on the machine.
#
#   run_collect.sh <output dir> [collect.py arguments...]
set -eo pipefail
source /opt/ros/noetic/setup.bash
source ~/ur5e_sim_ws/devel/setup.bash

here=$(cd "$(dirname "$0")" && pwd)
out=${1:?output dir}
shift
mkdir -p "$out"
out=$(cd "$out" && pwd)
export ROS_MASTER_URI=http://127.0.0.1:11411
export GAZEBO_MASTER_URI=http://127.0.0.1:11412
export ROS_LOG_DIR="$out/ros-logs"

groups=()
cleanup() {
    for pgid in "${groups[@]}"; do
        kill -INT -- "-$pgid" 2>/dev/null || true
    done
    sleep 6
    for pgid in "${groups[@]}"; do
        kill -9 -- "-$pgid" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT TERM

setsid roslaunch "$here/collect.launch" \
    base_pose_update_rate:="${UR5E_FM_BASE_RATE:-200.0}" \
    >"$out/launch.log" 2>&1 &
groups+=("$!")

for _ in $(seq 120); do
    if ! kill -0 "${groups[0]}" 2>/dev/null; then
        echo "bringup died" >&2; tail -40 "$out/launch.log" >&2; exit 1
    fi
    if rosparam get /forward_model_base_rate >/dev/null 2>&1; then break; fi
    sleep 1
done
rosparam get /forward_model_base_rate >/dev/null
# A leftover model would mean the whole session measures the wrong robot.
if grep -q "model name sim already exist" "$out/launch.log"; then
    echo "a previous model is still in gazebo - aborting" >&2; exit 1
fi

python3 "$here/collect.py" "$out" "$@" 2>&1 | tee "$out/collect.log"

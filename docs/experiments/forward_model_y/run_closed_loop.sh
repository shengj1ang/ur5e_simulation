#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Run the paired closed-loop end-effector trials in their own isolated bringup.
#
#   run_closed_loop.sh <output dir> [closed_loop.py arguments...]
set -eo pipefail
source /opt/ros/noetic/setup.bash
source ~/ur5e_sim_ws/devel/setup.bash

here=$(cd "$(dirname "$0")" && pwd)
out=${1:?output dir}
shift
mkdir -p "$out"
out=$(cd "$out" && pwd)
export ROS_MASTER_URI=http://127.0.0.1:11431
export GAZEBO_MASTER_URI=http://127.0.0.1:11432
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

# UR5E_FM_BASE_IMU=1 adds the read-only base acceleration source to the
# description, which the `truth` group needs. It is a session-wide choice: the
# plugin is loaded for every group so it cannot favour one of them.
imu=false
[[ "${UR5E_FM_BASE_IMU:-0}" == "1" ]] && imu=true

setsid roslaunch "$here/closed_loop.launch" \
    base_pose_update_rate:="${UR5E_FM_BASE_RATE:-200.0}" \
    base_imu:="$imu" \
    >"$out/launch.log" 2>&1 &
groups+=("$!")

for _ in $(seq 180); do
    if ! kill -0 "${groups[0]}" 2>/dev/null; then
        echo "bringup died" >&2; tail -40 "$out/launch.log" >&2; exit 1
    fi
    if rosparam get /regulate_in_world >/dev/null 2>&1; then break; fi
    sleep 1
done
rosparam get /regulate_in_world >/dev/null
if grep -q "model name sim already exist" "$out/launch.log"; then
    echo "a previous model is still in gazebo - aborting" >&2; exit 1
fi

python3 "$here/closed_loop.py" "$out" "$@" 2>&1 | tee "$out/closed_loop.log"

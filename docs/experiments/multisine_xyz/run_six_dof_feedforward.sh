#!/usr/bin/env bash
# Bring up the six-axis model with the six-axis feedforward and check its signs.
# Own process group per child, killed by group, so nothing is orphaned. Its own
# master and Gazebo ports, so it can run beside the other benches.
set -eo pipefail
source /opt/ros/noetic/setup.bash
source ~/ur5e_sim_ws/devel/setup.bash

out=${1:?output dir}
mkdir -p "$out"
out=$(cd "$out" && pwd)
export ROS_MASTER_URI=http://127.0.0.1:11415
export GAZEBO_MASTER_URI=http://127.0.0.1:11416
export ROS_LOG_DIR="$out/ros"

groups=()
cleanup() {
    for pgid in "${groups[@]}"; do kill -INT -- "-$pgid" 2>/dev/null || true; done
    sleep 6
    for pgid in "${groups[@]}"; do kill -9 -- "-$pgid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM

setsid roslaunch sim_bringup with_moveit_new.launch gui:=false headless:=true \
    six_dof_gantry:=true base_feedforward_mode:=six_dof >"$out/bringup.log" 2>&1 &
groups+=("$!")

for _ in $(seq 90); do
    if ! kill -0 "${groups[0]}" 2>/dev/null; then
        echo "bringup died" >&2; tail -30 "$out/bringup.log" >&2; exit 1
    fi
    if rosparam get /robot_description >/dev/null 2>&1; then break; fi
    sleep 1
done
rosparam get /robot_description >/dev/null
if grep -q "model name sim already exist" "$out/bringup.log"; then
    echo "a previous model is still in gazebo - aborting" >&2; exit 1
fi

# The arm's Cartesian controller and the PID node live here, not in the
# bringup, and base_feedforward_mode is a parameter it reads at init.
setsid roslaunch sim_pid_control pid_controller.launch     base_feedforward_mode:=six_dof >"$out/pid.log" 2>&1 &
groups+=("$!")
# Both controllers have to be up: the trajectory one to drive the arm off its
# singular spawn pose, the Cartesian one to take over afterwards.
for _ in $(seq 90); do
    if rostopic info /arm_joint_controller/follow_joint_trajectory/goal >/dev/null 2>&1        && rostopic info /sim_cartesian_velocity_controller_sim/inertial_feedforward_state             >/dev/null 2>&1; then break; fi
    sleep 1
done
rostopic info /arm_joint_controller/follow_joint_trajectory/goal >/dev/null

python3 "$(dirname "$0")/verify_six_dof_feedforward.py" "$out" 2>&1 | tee "$out/verify.log"

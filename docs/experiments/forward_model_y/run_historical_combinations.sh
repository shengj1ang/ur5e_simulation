#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Run the historical controllers with the current six-axis gantry in a fresh world per case.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=${1:?output directory}
session=$(realpath "${2:?session.json from the current matrix}")
shift 2
cases=(translation_1 mixed_1 translation_2 mixed_2)
if (( $# )); then cases=("$@"); fi

old_ws=${UR5E_HISTORICAL_WS:-$HOME/ur5e_old_ws}
old_control=${UR5E_HISTORICAL_CONTROL_SRC:-$old_ws/src/ur5e_simulation/sim_control}
source "${UR5E_CURRENT_WS:-$HOME/ur5e_sim_ws}/devel/setup.bash"
mkdir -p "$out"
out=$(realpath "$out")
# Expose only the old control packages. Adding the whole old workspace also
# shadows the current URDF, launch files and six-axis gantry configuration.
overlay="$out/old-control-overlay"
mkdir -p "$overlay/share" "$overlay/lib"
touch "$overlay/.catkin"
ln -sfn "$old_control/sim_pid_control" "$overlay/share/sim_pid_control"
ln -sfn "$old_control/sim_cartesian_velocity_control" "$overlay/share/sim_cartesian_velocity_control"
ln -sfn "$old_ws/devel/lib/sim_pid_control" "$overlay/lib/sim_pid_control"
ln -sfn "$old_ws/devel/lib/libsim_cartesian_velocity_control.so" "$overlay/lib/"
export ROS_PACKAGE_PATH="$old_control/sim_pid_control:$old_control/sim_cartesian_velocity_control:$ROS_PACKAGE_PATH"
export CMAKE_PREFIX_PATH="$overlay:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$overlay/lib:$LD_LIBRARY_PATH"
[[ $(rospack find sim_pid_control) == "$old_control/sim_pid_control" ]]
pid_node="$old_ws/devel/lib/sim_pid_control/pid_controller_node"
[[ $(readlink -f "$(catkin_find --first-only --libexec sim_pid_control pid_controller_node)") == "$pid_node" ]]
export ROS_MASTER_URI=${UR5E_HISTORICAL_ROS_MASTER_URI:-http://127.0.0.1:11615}
export GAZEBO_MASTER_URI=${UR5E_HISTORICAL_GAZEBO_MASTER_URI:-http://127.0.0.1:11616}
export PYTHONUNBUFFERED=1

python3 - "$ROS_MASTER_URI" "$GAZEBO_MASTER_URI" <<'PY'
import socket
import sys
from urllib.parse import urlparse

for uri in sys.argv[1:]:
    address = urlparse(uri)
    try:
        connection = socket.create_connection((address.hostname, address.port), timeout=0.5)
    except OSError:
        continue
    connection.close()
    raise SystemExit(f"Simulation port already in use at {uri}")
PY

for case_name in "${cases[@]}"; do
    case "$case_name" in translation_[12]|mixed_[12]) ;; *) echo "Unknown case $case_name" >&2; exit 2 ;; esac
    (
        trial="$out/$case_name"
        mkdir "$trial"
        export ROS_LOG_DIR="$trial/ros"
        echo "Starting $case_name"
        setsid roslaunch --sigint-timeout=3 --sigterm-timeout=2 "$here/historical_combinations.launch" \
            "model:=$here/combination_carriage.xacro" \
            "joint_pid_gains:=${UR5E_HISTORICAL_JOINT_PID_GAINS:-true}" \
            >"$trial/bringup.log" 2>&1 &
        launch=$!
        cleanup() {
            kill -INT "$launch" 2>/dev/null || true
            wait "$launch" 2>/dev/null || true
        }
        trap cleanup EXIT
        trap 'exit 130' INT TERM
        for _ in $(seq 90); do
            if ! kill -0 "$launch" 2>/dev/null; then
                tail -30 "$trial/bringup.log" >&2
                exit 1
            fi
            if timeout 3 rosservice call /gazebo/get_model_state sim world 2>/dev/null |
               grep -q '^success: True'; then
                break
            fi
            sleep 1
        done
        timeout 3 rosservice call /gazebo/get_model_state sim world | grep '^success: True'
        timeout 240 python3 "$here/compare_historical.py" "$trial" "$session" "$case_name" \
            2>&1 | tee "$trial/verify.log"

        gazebo_pid=$(rosnode info /gazebo | awk '/^Pid:/ {print $2}')
        control_pid=$(rosnode info /sim_pid_controller | awk '/^Pid:/ {print $2}')
        controller="$old_ws/devel/lib/libsim_cartesian_velocity_control.so"
        grep -F "$controller" "/proc/$gazebo_pid/maps" > "$trial/plugin-mapping.txt"
        [[ $(readlink -f "/proc/$control_pid/exe") == "$pid_node" ]]
        rosnode info /sim_pid_controller > "$trial/pid-node.txt"
        grep -q '/historical/base_pose_ground_truth' "$trial/pid-node.txt"
        sha256sum "$controller" "$pid_node" > "$trial/controller-sha256.txt"
    )
done

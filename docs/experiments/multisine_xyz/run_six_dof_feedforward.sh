#!/usr/bin/env bash
# Start a fresh six-axis Gazebo instance for each selected compensation mode.
set -eo pipefail
source /opt/ros/noetic/setup.bash
source "${UR5E_STAGE4_SETUP:-$HOME/ur5e_sim_ws/devel/setup.bash}"
if [[ -n ${UR5E_STAGE4_PACKAGE_PATH:-} ]]; then
    export ROS_PACKAGE_PATH="$UR5E_STAGE4_PACKAGE_PATH"
fi

out=${1:?output dir}
mode=${2:-six_dof}
if (($# > 1)); then shift 2; else shift; fi
case "$mode" in off|legacy|six_dof) ;; *) echo "invalid mode: $mode" >&2; exit 2 ;; esac
mkdir -p "$out/$mode"
out=$(cd "$out/$mode" && pwd)
export ROS_MASTER_URI="${UR5E_STAGE4_ROS_MASTER_URI:-http://127.0.0.1:11415}"
export GAZEBO_MASTER_URI="${UR5E_STAGE4_GAZEBO_MASTER_URI:-http://127.0.0.1:11416}"
export ROS_LOG_DIR="$out/ros"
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
    raise SystemExit('Simulation port already in use at ' + uri)
PY

groups=()
cleanup() {
    # roslaunch gives nodes their own process groups and reaps them on exit.
    for ((i=${#groups[@]}-1; i>=0; i--)); do
        kill -INT "${groups[i]}" 2>/dev/null || true
        wait "${groups[i]}" || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT TERM

setsid roslaunch --sigint-timeout=3 --sigterm-timeout=2 \
    "$(rospack find sim_bringup)/launch/with_moveit_new.launch" \
    gui:=false headless:=true six_dof_gantry:=true >"$out/bringup.log" 2>&1 &
groups+=("$!")

spawned=false
for _ in $(seq 90); do
    if ! kill -0 "${groups[0]}" 2>/dev/null; then
        echo "bringup died" >&2; tail -30 "$out/bringup.log" >&2; exit 1
    fi
    # The spawn service can time out while the queued entity is still being
    # installed. Verify the model through the running simulator itself.
    if timeout 3 rosservice call /gazebo/get_model_state sim world 2>/dev/null |
       grep -q '^success: True'; then
        spawned=true
        break
    fi
    sleep 1
done
if ! $spawned; then
    echo "Gazebo did not spawn a fresh model" >&2; exit 1
fi

# The arm's Cartesian controller and the PID node live here, not in the
# bringup, and base_feedforward_mode is a parameter it reads at init.
pid_package=$(rospack find sim_pid_control)
pid_overrides=${UR5E_STAGE4_PID_OVERRIDES:-$pid_package/config/pid_params_6dof.yaml}
cp "$pid_overrides" "$out/pid-overrides.yaml"
setsid roslaunch --sigint-timeout=3 --sigterm-timeout=2 \
    "$pid_package/launch/pid_controller.launch" \
    "base_feedforward_mode:=$mode" \
    "PID_OVERRIDES_FILE:=$out/pid-overrides.yaml" >"$out/pid.log" 2>&1 &
groups+=("$!")
# Both controllers have to be up: the trajectory one to drive the arm off its
# singular spawn pose, the Cartesian one to take over afterwards.
for _ in $(seq 90); do
    if rostopic info /arm_joint_controller/follow_joint_trajectory/goal >/dev/null 2>&1 &&
       rostopic info /sim_cartesian_velocity_controller_sim/inertial_feedforward_state >/dev/null 2>&1; then
        break
    fi
    sleep 1
done
rostopic info /arm_joint_controller/follow_joint_trajectory/goal >/dev/null

python3 "$(dirname "$0")/verify_six_dof_feedforward.py" "$out" --mode "$mode" "$@" 2>&1 | tee "$out/verify.log"

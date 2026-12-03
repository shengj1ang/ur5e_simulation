#!/usr/bin/env bash
# Start a fresh six-axis Gazebo instance and run one Stage 5 block in it.
#
#   run_stage5_batch.sh <output dir> <mode> <manifest dir> [extra verify args]
#
# The output directory gets a <mode> subdirectory, as Stage 4's runner does.
# The manifest directory is written by cases_stage5.py and is shared, read
# only, by all three modes of a block - that is what makes the disturbance
# identical rather than merely equivalent.
#
# UR5E_STAGE5_SETUP, _PACKAGE_PATH, _ROS_MASTER_URI, _GAZEBO_MASTER_URI and
# _PID_OVERRIDES mirror the UR5E_STAGE4_* variables and fall back to them, so
# an overlay workspace already set up for Stage 4 drives this unchanged.
set -eo pipefail
source /opt/ros/noetic/setup.bash
source "${UR5E_STAGE5_SETUP:-${UR5E_STAGE4_SETUP:-$HOME/ur5e_sim_ws/devel/setup.bash}}"
package_path=${UR5E_STAGE5_PACKAGE_PATH:-${UR5E_STAGE4_PACKAGE_PATH:-}}
if [[ -n $package_path ]]; then
    export ROS_PACKAGE_PATH="$package_path"
fi

out=${1:?output dir}
mode=${2:?mode}
manifest=${3:?manifest dir}
shift 3
case "$mode" in off|legacy|six_dof) ;; *) echo "invalid mode: $mode" >&2; exit 2 ;; esac
[[ -f $manifest/manifest.yaml ]] || { echo "no manifest.yaml in $manifest" >&2; exit 2; }
manifest=$(cd "$manifest" && pwd)
mkdir -p "$out/$mode"
out=$(cd "$out/$mode" && pwd)
export ROS_MASTER_URI="${UR5E_STAGE5_ROS_MASTER_URI:-${UR5E_STAGE4_ROS_MASTER_URI:-http://127.0.0.1:11415}}"
export GAZEBO_MASTER_URI="${UR5E_STAGE5_GAZEBO_MASTER_URI:-${UR5E_STAGE4_GAZEBO_MASTER_URI:-http://127.0.0.1:11416}}"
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
pid_overrides=${UR5E_STAGE5_PID_OVERRIDES:-${UR5E_STAGE4_PID_OVERRIDES:-$pid_package/config/pid_params_6dof.yaml}}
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

python3 "$(dirname "$0")/verify_stage5_batch.py" "$out" --mode "$mode" \
    --manifest "$manifest" "$@" 2>&1 | tee "$out/verify.log"

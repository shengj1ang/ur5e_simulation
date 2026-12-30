#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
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

model=()
if [[ -n ${UR5E_STAGE4_MODEL:-} ]]; then
    model+=("model:=$UR5E_STAGE4_MODEL")
fi
setsid roslaunch --sigint-timeout=3 --sigterm-timeout=2 \
    "$(rospack find sim_bringup)/launch/with_moveit_new.launch" \
    gui:=false headless:=true six_dof_gantry:=true \
    "joint_pid_gains:=${UR5E_STAGE4_JOINT_PID_GAINS:-true}" "${model[@]}" >"$out/bringup.log" 2>&1 &
groups+=("$!")

spawned=false
for _ in $(seq 90); do
    if ! kill -0 "${groups[0]}" 2>/dev/null; then
        echo "bringup died" >&2; tail -30 "$out/bringup.log" >&2; exit 1
    fi
    # The spawn service can time out while the queued entity is still being
    # installed. Verify the model through the running simulator itself.
    if timeout --kill-after=1 8 rosservice call /gazebo/get_model_state sim world \
         >"$out/spawn-check.log" 2>&1 && grep -q '^success: True' "$out/spawn-check.log"; then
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
reference_pd=()
pid_overrides=${UR5E_STAGE4_PID_OVERRIDES:-$pid_package/config/pid_params_6dof.yaml}
cp "$pid_overrides" "$out/pid-overrides.yaml"
if [[ -n ${UR5E_STAGE4_REFERENCE_PD_FILE:-} ]]; then
    if [[ ${UR5E_STAGE4_JOINT_PID_GAINS:-true} != false ]]; then
        echo "Reference PD coefficients require the direct-position servo" >&2
        exit 2
    fi
    cp "$UR5E_STAGE4_REFERENCE_PD_FILE" "$out/reference-pd.yaml"
    rosparam load "$out/reference-pd.yaml" /sim_cartesian_velocity_controller_sim/inertia_reference_pd
    # Pass the file to the launch as well, so the key is uploaded once more
    # after pid_controller.launch has loaded the controller's own namespace.
    # This is defensive and not a known fix: on 2026-12-06 this upload did not
    # reach the controller - it logged "requires Gazebo PD gains with zero I"
    # and ran with the feedforward off - while the archived 20261205 matrix on
    # the same script logged "applying offsets using reference PD". Loading it
    # twice did not change that, so the cause is still open. A run that needs
    # these coefficients has to check the controller said it took them.
    reference_pd=("inertia_reference_pd_file:=$out/reference-pd.yaml")
fi
gate=()
if [[ -n ${UR5E_STAGE4_ROTATION_GATE:-} ]]; then
    gate+=("rotation_gate:=$UR5E_STAGE4_ROTATION_GATE")
fi
# A three element list, e.g. "[0.0, 0.0, 0.0]". The controller reads the weight
# once at init, so a scan over it needs one bringup per point.
if [[ -n ${UR5E_STAGE4_INERTIA_GAIN:-} ]]; then
    gate+=("inertia_feedforward_gain:=$UR5E_STAGE4_INERTIA_GAIN")
fi
# false keeps the whole correction; a list such as "[x, y]" projects those axes
# onto the disturbance direction and discards the rest.
if [[ -n ${UR5E_STAGE4_INERTIA_PROJECT:-} ]]; then
    gate+=("inertia_project_translation:=$UR5E_STAGE4_INERTIA_PROJECT")
fi
# The learned correction on the model torque, each a flat row-major list of
# three numbers per joint. Empty leaves it at zero, the model on its own.
for key in ACCELERATION RATE; do
    var="UR5E_STAGE4_INERTIA_CORRECTION_$key"
    if [[ -n ${!var:-} ]]; then
        gate+=("inertia_correction_${key,,}:=${!var}")
    fi
done
if [[ -n ${UR5E_STAGE4_INERTIA_CORRECTION_HZ:-} ]]; then
    gate+=("inertia_correction_low_pass_hz:=$UR5E_STAGE4_INERTIA_CORRECTION_HZ")
fi
setsid roslaunch --sigint-timeout=3 --sigterm-timeout=2 \
    "$pid_package/launch/pid_controller.launch" \
    "base_feedforward_mode:=$mode" \
    "${gate[@]}" "${reference_pd[@]}" \
    "PID_OVERRIDES_FILE:=$out/pid-overrides.yaml" >"$out/pid.log" 2>&1 &
groups+=("$!")
# Both controllers have to be up: the trajectory one to drive the arm off its
# singular spawn pose, the Cartesian one to take over afterwards. The feedback-
# only comparison can use the kinematic servo, which has no inertia diagnostics.
controllers_ready() {
    rostopic info /arm_joint_controller/follow_joint_trajectory/goal >/dev/null 2>&1 || return 1
    if [[ $mode == off ]]; then
        local controllers
        controllers=$(rosservice call /controller_manager/list_controllers) || return 1
        [[ $controllers == *"sim_cartesian_velocity_controller_sim"* ]]
    else
        rostopic info /sim_cartesian_velocity_controller_sim/inertial_feedforward_state >/dev/null 2>&1
    fi
}
for _ in $(seq 90); do
    if controllers_ready; then
        break
    fi
    sleep 1
done
controllers_ready

verifier=${UR5E_STAGE4_VERIFIER:-$(dirname "$0")/verify_six_dof_feedforward.py}
python3 "$verifier" "$out" --mode "$mode" "$@" 2>&1 | tee "$out/verify.log"

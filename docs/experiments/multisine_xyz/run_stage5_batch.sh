#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Start a fresh six-axis Gazebo instance and run one Stage 5 block in it.
#
#   run_stage5_batch.sh <output dir> <variant> <manifest dir> [extra verify args]
#
# The output directory gets a <variant> subdirectory, as Stage 4's runner does.
#
# A variant is a controller mode plus the settings that mode is run at. Three
# of the five are a mode on its own; the other two are mode six_dof at the
# commanded rotation gate, the second also at a retuned rotation weight:
#
#   off             base_feedforward_mode off
#   legacy          base_feedforward_mode legacy
#   six_dof         six_dof, measured gate, weight 1.0
#   six_dof_gated   six_dof, commanded gate, weight 1.0   <- the gate change alone
#   six_dof_tuned   six_dof, commanded gate, weight from UR5E_STAGE5_ROTATION_GAIN
#
# six_dof_gated is deliberately pinned to weight 1.0: holding the weight while
# the gate changes, and then the gate while the weight changes, is what lets
# the two be reported apart instead of as one combined difference.
#
# UR5E_STAGE5_ROTATION_GAIN overrides the weight of any six_dof variant, and
# UR5E_STAGE5_LABEL overrides the output subdirectory and the variant recorded
# in the rows. Together they are how a gain sweep runs: one point per label,
# all of them mode six_dof at the commanded gate.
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
variant=${2:?variant}
manifest=${3:?manifest dir}
shift 3
case "$variant" in
    off)           ff_mode=off     ; gate=''          ; gain='' ;;
    legacy)        ff_mode=legacy  ; gate=''          ; gain='' ;;
    six_dof)       ff_mode=six_dof ; gate=measured    ; gain=1.0 ;;
    six_dof_gated) ff_mode=six_dof ; gate=commanded   ; gain=1.0 ;;
    six_dof_tuned) ff_mode=six_dof ; gate=commanded
                   gain=${UR5E_STAGE5_ROTATION_GAIN:?six_dof_tuned needs UR5E_STAGE5_ROTATION_GAIN} ;;
    *) echo "invalid variant: $variant" >&2; exit 2 ;;
esac
# A sweep point: same gate, one weight per point, its own label.
#
# The override reaches six_dof_tuned ONLY. six_dof and six_dof_gated are pinned
# to 1.0 by definition - holding the weight while the gate changes, and then the
# gate while the weight changes, is the whole reason the two can be reported
# apart - so letting a sweep variable move them would silently turn a five-way
# comparison into a measurement of nothing. It is refused on off and legacy,
# which have no rotational term at all, rather than ignored.
if [[ -n ${UR5E_STAGE5_ROTATION_GAIN:-} ]]; then
    case "$variant" in
        six_dof_tuned) gain=$UR5E_STAGE5_ROTATION_GAIN ;;
        *)
            # Ignored, not applied, and said out loud. A five-variant sweep runs
            # every variant in one process and so sees one environment, where
            # the natural reading of this variable is "the tuned variant's
            # weight"; refusing the run instead would fail the four variants
            # that are not being swept. What must never happen is the value
            # silently moving a pinned variant, because six_dof and
            # six_dof_gated are pinned to 1.0 precisely so that the gate change
            # and the weight change can be reported apart. They keep 1.0 here.
            echo "note: UR5E_STAGE5_ROTATION_GAIN=$UR5E_STAGE5_ROTATION_GAIN"                  "ignored for variant $variant (weight stays ${gain:-the mode default});"                  "it applies to six_dof_tuned only" >&2 ;;
    esac
fi
label=${UR5E_STAGE5_LABEL:-$variant}
[[ -f $manifest/manifest.yaml ]] || { echo "no manifest.yaml in $manifest" >&2; exit 2; }
manifest=$(cd "$manifest" && pwd)
mkdir -p "$out/$label"
out=$(cd "$out/$label" && pwd)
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
# What this variant is, beside its own rows, so a result directory says how it
# was launched without the launch log having to be read.
cat >"$out/variant.json" <<JSON
{"variant": "$label", "base_feedforward_mode": "$ff_mode",
 "rotation_gate": "${gate:-default}", "inertia_rotation_gain": "${gain:-default}"}
JSON
launch_args=("base_feedforward_mode:=$ff_mode")
verify_args=(--mode "$ff_mode" --variant "$label")
if [[ -n $gate ]]; then
    launch_args+=("rotation_gate:=$gate")
    verify_args+=(--expect-gate "$gate")
fi
if [[ -n $gain ]]; then
    launch_args+=("inertia_rotation_gain:=$gain")
    verify_args+=(--expect-gain "$gain")
fi
setsid roslaunch --sigint-timeout=3 --sigterm-timeout=2 \
    "$pid_package/launch/pid_controller.launch" \
    "${launch_args[@]}" \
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

python3 "$(dirname "$0")/verify_stage5_batch.py" "$out" "${verify_args[@]}" \
    --manifest "$manifest" "$@" 2>&1 | tee "$out/verify.log"

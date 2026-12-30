#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Record one pane of a control-scheme comparison, in the configuration the
# reported experiment ran in.
#
#   record_scheme.sh <pane dir> <np|no_np> <off|six_dof> <none|ridge|mlp128> \
#                    <case> [centre "X Y Z"]
#
# Why this wrapper and not docs/video/video_session.sh: that script records
# every group inside one bringup, which it can because the groups there differ
# only in what one topic carries. The three comparisons this is for differ in
# things the controller reads once at init - the Cartesian profile's N_p rows,
# base_feedforward_mode, the inertia weight - so a pane is a bringup, and the
# panes are tied together by pinning every camera to one centre instead.
#
# Everything else is lifted verbatim from the drive_band.sh run behind the
# report's band-limited residual comparison: the same verifier, the same
# six-axis carriage description, the same commanded rotation gate, the same
# torque-limited joint servo, the same [x, y] projection, the same two phase
# seeds, the same band-limited checkpoints. The two knobs this exposes are the
# two the comparisons are about.
#
#   np     | no_np    which Cartesian profile: pid_params_6dof_ff.yaml has the
#                     outer translational feedforward at unity on the three
#                     translation rows, pid_params_6dof.yaml zeroes N_p and
#                     N_d. Both share the same optimised world-frame feedback.
#   off    | six_dof  base_feedforward_mode. six_dof runs the inertia weight at
#                     [1, 1, 1], the weight the model itself gives; off leaves
#                     the torque at zero while the diagnostics keep publishing,
#                     which is the control condition.
#   none | ridge | mlp128   the learned acceleration residual on top of the
#                     second-order base model, from the band-limited
#                     checkpoints.
set -eo pipefail

pane=${1:?usage: record_scheme.sh pane np|no_np off|six_dof none|ridge|mlp128 case [centre]}
profile=${2:?}
mode=${3:?}
residual=${4:?}
case_name=${5:?}
centre=${6:-}

WS=${UR5E_WS:-$HOME/ur5e_sim_ws}
SRC="$WS/src/ur5e_simulation"
FMY="$SRC/docs/experiments/forward_model_y"
VIDEO="$SRC/docs/video"
RUNNER="$SRC/docs/experiments/multisine_xyz/run_six_dof_feedforward.sh"
PID="$SRC/sim_control/sim_pid_control/config"
MODELS=${UR5E_VIDEO_MODELS:-$WS/experiment_results/models_bandlimited}

case "$profile" in
    np)    overrides="$PID/pid_params_6dof_ff.yaml" ;;
    no_np) overrides="$PID/pid_params_6dof.yaml" ;;
    *) echo "profile must be np or no_np" >&2; exit 2 ;;
esac
case "$mode" in off|six_dof) ;; *) echo "mode must be off or six_dof" >&2; exit 2 ;; esac
case "$residual" in none|ridge|mlp128) ;; *) echo "unknown residual: $residual" >&2; exit 2 ;; esac
if [[ $mode == off && $residual != none ]]; then
    echo "a residual needs the feedforward: mode off only takes none" >&2; exit 2
fi

mkdir -p "$pane"
pane=$(cd "$pane" && pwd)
source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"

export UR5E_STAGE4_VERIFIER="$FMY/compare_combinations.py"
export UR5E_STAGE4_MODEL="/opt/ros/noetic/bin/xacro $FMY/combination_carriage.xacro"
export UR5E_STAGE4_ROTATION_GATE=commanded
export UR5E_STAGE4_JOINT_PID_GAINS=true
export UR5E_STAGE4_PID_OVERRIDES="$overrides"
export UR5E_STAGE4_INERTIA_PROJECT="[x, y]"
unset UR5E_STAGE4_REFERENCE_PD_FILE
if [[ $mode == six_dof ]]; then
    export UR5E_STAGE4_INERTIA_GAIN="[1.0, 1.0, 1.0]"
else
    export UR5E_STAGE4_INERTIA_GAIN=""
fi
# Ports of this recording's own, so a stray experiment cannot be mistaken for
# this bringup or collide with it.
export UR5E_STAGE4_ROS_MASTER_URI=${UR5E_VIDEO_ROS_MASTER_URI:-http://127.0.0.1:11461}
export UR5E_STAGE4_GAZEBO_MASTER_URI=${UR5E_VIDEO_GAZEBO_MASTER_URI:-http://127.0.0.1:11462}
export ROS_MASTER_URI="$UR5E_STAGE4_ROS_MASTER_URI"
# Camera sensors need a GL context. :0 is the VM's SVGA3D device; Xvfb falls
# back to llvmpipe and renders a handful of frames in the time this takes.
export DISPLAY="${UR5E_VIDEO_DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"

rm -rf "$pane/frames" "$pane/$mode"
mkdir -p "$pane/frames"

rig_pid=""
cleanup() { [[ -n $rig_pid ]] && kill -9 "$rig_pid" 2>/dev/null || true; }
trap cleanup EXIT
trap 'exit 130' INT TERM

aim=()
if [[ -n $centre ]]; then
    # shellcheck disable=SC2206
    aim=(--centre $centre)
fi
python3 "$VIDEO/rig_six_axis.py" \
        --session "$pane/$mode/session.json" --frames "$pane/frames" \
        --rod-axis z --max-update-rate "${UR5E_VIDEO_UPDATE_RATE:-120}" \
        "${aim[@]}" >"$pane/rig.log" 2>&1 &
rig_pid=$!

{
  echo "pane=$(basename "$pane") profile=$profile mode=$mode residual=$residual case=$case_name"
  echo "overrides=$overrides"
  echo "inertia_gain=${UR5E_STAGE4_INERTIA_GAIN:-<unset>}"
  echo "models=$MODELS"
  echo "centre=${centre:-<own target>}"
} >"$pane/pane.txt"

bash "$RUNNER" "$pane" "$mode" \
     --models "$MODELS" --seeds 1154169960 1665784629 \
     --only-cell "$case_name" second_order "$residual" \
     >"$pane/run.log" 2>&1 || { echo "the $(basename "$pane") run failed" >&2
                                tail -30 "$pane/run.log" >&2; exit 1; }
grep -q "ALL DONE" "$pane/$mode/verify.log" || {
    echo "the trial did not finish" >&2; tail -30 "$pane/$mode/verify.log" >&2; exit 1; }
kill -9 "$rig_pid" 2>/dev/null || true
rig_pid=""

grep -q RIG_SPAWNED "$pane/rig.log" || {
    echo "the camera rig never spawned" >&2; cat "$pane/rig.log" >&2; exit 1; }
wide=$(ls "$pane/frames/wide" 2>/dev/null | wc -l)
macro=$(ls "$pane/frames/macro" 2>/dev/null | wc -l)
echo "RECORDED $(basename "$pane"): $wide wide, $macro macro frames"
grep -E "RIG_SPAWNED|PHYSICS|CENTRE_OFFSET_MM" "$pane/rig.log"

# Gazebo numbers saved frames with a plain counter, so the assembler's "frame N
# is at RIG_SPAWNED + N/30 simulated seconds" holds only while no frame is
# dropped. A sensor that cannot keep up does not report anything - it simply
# renders fewer frames - so the only way to know is to count them against the
# simulated time the rig was alive for. At 0.12 real time each camera owes 3.6
# frames of wall work a second; raise UR5E_VIDEO_UPDATE_RATE and this is what
# starts failing.
python3 - "$pane" "$mode" <<'PY'
import csv, glob, re, sys
from pathlib import Path

pane, mode = Path(sys.argv[1]), sys.argv[2]
spawn = float(re.search(r"RIG_SPAWNED sim_time=([\d.]+)",
                        (pane / "rig.log").read_text()).group(1))
trial = next((pane / mode / "trials").iterdir())
rows = list(csv.DictReader((trial / "tip.csv").open()))
span = float(rows[-1]["t"]) - spawn
owed = span * 30.0
for camera in ("wide", "macro"):
    have = len(glob.glob(str(pane / "frames" / camera / "*.jpg")))
    print("COVERAGE %-5s %4d frames for %.2f s of simulated time "
          "(%.0f owed, %.1f%%)" % (camera, have, span, owed, 100.0 * have / owed))
    if have < 0.98 * owed:
        sys.exit("FRAMES DROPPED: the %s camera rendered %d of the %.0f frames it "
                 "owed, so a frame number no longer gives a simulated instant and "
                 "the panes cannot be aligned. Lower UR5E_VIDEO_UPDATE_RATE and "
                 "record this pane again." % (camera, have, owed))
PY
# The quiet gate the experiment screens trials with, and the weights the
# controller logged taking, so a pane that is not the configuration it claims
# is visible here rather than three steps later in the assembler.
python3 - "$pane/$mode/trials.csv" <<'PY'
import csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))
for row in rows:
    print("TRIAL %s %s/%s  RMS %.3f mm  pre_roll %.3f mm  start_offset %.3f mm  "
          "active %.2f  rot_active %.2f  fallback %s"
          % (row["case"], row["estimator"], row["residual"],
             float(row["position_rms_mm"]), float(row["pre_roll_rms_mm"]),
             float(row["start_offset_mm"]), float(row["active"]),
             float(row["rotation_active"]), row["fallback_steps"]))
    if float(row["pre_roll_rms_mm"]) > 3.0:
        sys.exit("QUIET GATE FAILED: pre-roll RMS %.3f mm exceeds the 3 mm "
                 "threshold, so this trial is not valid - record it again"
                 % float(row["pre_roll_rms_mm"]))
PY
grep -E "inertia|feedforward" "$pane/$mode/pid.log" | grep -iE "weight|gain|mode|correction|applying|project" | head -12 || true

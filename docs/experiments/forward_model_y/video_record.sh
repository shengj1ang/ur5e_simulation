#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Record one side of the forward-model comparison video.
#
#   video_record.sh <label> <group> <condition> [pose] [phase_slot_ms]
#
# Modelled on docs/video/record.sh and deliberately kept close to it: the same
# bringup, the same staging, the same camera rig, the same throttled physics, so
# this footage can sit beside the existing comparison video rather than beside a
# differently made one. The one substitution is the disturbance injector -
# record.sh runs the shipped gantry_disturbance node, which is always the
# `deployed` group, and this runs video_drive.py, which can be any group.
#
# Frames land in <out>/<label>/frames/{wide,macro}; the world-frame tool and
# base traces in <out>/<label>/{ee,base}.csv, in the same rostopic echo -p
# format docs/video/assemble.py reads.
set -eo pipefail

label=${1:?usage: video_record.sh label group condition}
group=${2:?}
condition=${3:-periodic_1hz}
# Default to the picking pose. The deployed Y feedforward weight is tuned for
# it; at `init` that weight is documented in sim_vel_controller.yaml to raise
# the Y error slightly, so a Y comparison there has no headroom to show.
pose=${4:-1st_reco_start}
# The phase slot of the repetition this clip stands in for, so the footage
# reproduces that trial's timing rather than landing somewhere arbitrary.
slot=${5:-0}

here=$(cd "$(dirname "$0")" && pwd)
video=$(cd "$here/../../video" && pwd)
out=${UR5E_FM_VIDEO_OUT:-$here/video_out}
run="$out/$label"
rm -rf "$run"
mkdir -p "$run/frames"

source /opt/ros/noetic/setup.bash
source ~/ur5e_sim_ws/devel/setup.bash

export ROS_MASTER_URI=http://127.0.0.1:11441
export GAZEBO_MASTER_URI=http://127.0.0.1:11442
export ROS_LOG_DIR="$run/ros-logs"
export PYTHONPATH="$video:$PYTHONPATH"
# Camera sensors need a GL context. :0 is the VM's SVGA3D device; Xvfb falls
# back to llvmpipe and renders a handful of frames in the time this takes.
export DISPLAY="${UR5E_VIDEO_DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
rate=${UR5E_VIDEO_UPDATE_RATE:-250}

pids=()
cleanup() {
    kill -INT "${pids[@]}" 2>/dev/null || true
    sleep 3
    kill -9 "${pids[@]}" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM

roslaunch "$video/video_new.launch" >"$run/launch.log" 2>&1 &
pids+=($!)

for _ in $(seq 180); do
    rosservice list 2>/dev/null | grep -q /controller_manager/switch_controller && break
    sleep 1
done

# The datum rod lies across the motion: a Y disturbance read against a vertical
# rod is legible, against a horizontal one it is not.
python3 "$video/stage.py" --pose "$pose" --frames "$run/frames" \
        --rod-axis z --max-update-rate "$rate" >"$run/stage.log" 2>&1 &
stage_pid=$!
pids+=($stage_pid)
for _ in $(seq 180); do
    grep -q RIG_SPAWNED "$run/stage.log" 2>/dev/null && break
    kill -0 $stage_pid 2>/dev/null || { echo "staging died:" >&2; cat "$run/stage.log" >&2; exit 1; }
    sleep 1
done
grep -q RIG_SPAWNED "$run/stage.log" || {
    echo "camera rig never spawned:" >&2; cat "$run/stage.log" >&2; exit 1; }
cat "$run/stage.log"

rostopic echo -p /ee_pose_ground_truth   >"$run/ee.csv"   2>/dev/null & pids+=($!)
rostopic echo -p /base_pose_ground_truth >"$run/base.csv" 2>/dev/null & pids+=($!)
sleep 2

python3 "$here/video_drive.py" --group "$group" --condition "$condition" \
        --phase-slot "$slot" 2>&1 | tee "$run/drive.log"
grep -q "DRIVE DONE" "$run/drive.log" || { echo "the drive did not finish" >&2; exit 1; }
sleep 1

echo "RECORDED $label ($group, $condition): \
$(ls "$run/frames/wide" 2>/dev/null | wc -l) wide, \
$(ls "$run/frames/macro" 2>/dev/null | wc -l) macro frames"

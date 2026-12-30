#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Record every group for the comparison video inside ONE bringup.
#
#   video_session.sh <out dir> <condition[,condition...]> [pose] [phase_slot_ms] [groups...]
#
# Why one bringup and not one per group, which is what the first version of
# this did and what docs/video/record.sh does: staging sets the world target
# from wherever the tool happens to settle, so a separate bringup per group
# means a separate target per group, and the three clips are then three
# unpaired runs from three sessions. The error tables are paired for exactly
# that reason, and a clip that is not paired can disagree with them - which is
# what happened. Staging once and driving each group in turn gives every clip
# the same target, the same settled arm and one continuous frame sequence.
#
# Gazebo numbers saved frames from the moment the sensor starts, on the
# simulation clock, so a single sequence can be cut into one window per group
# as long as each group's start is recorded. That is what segments.csv is.
set -eo pipefail

out=${1:?usage: video_session.sh out condition [pose] [slot] [groups...]}
IFS=, read -ra conditions <<< "${2:-tone_5hz}"
pose=${3:-1st_reco_start}
slot=${4:-0}
shift 4 2>/dev/null || shift $#
groups=("$@")
[[ ${#groups[@]} -eq 0 ]] && groups=(none deployed aligned learned)

here=$(cd "$(dirname "$0")" && pwd)
video=${UR5E_VIDEO_ASSETS:-"$here/../../video"}
video=$(cd "$video" && pwd)
models=${UR5E_VIDEO_MODELS:-"$here/results"}
mkdir -p "$out"
out=$(cd "$out" && pwd)
rm -rf "$out/frames" "$out/segments.csv"
mkdir -p "$out/frames"

source /opt/ros/noetic/setup.bash
case "${UR5E_VIDEO_VARIANT:-current}" in
    current)
        source ~/ur5e_sim_ws/devel/setup.bash
        launch="$video/video_new.launch"
        ;;
    historical)
        source ~/ur5e_old_ws/devel/setup.bash
        launch="$video/video_old.launch"
        ;;
    *) echo 'UR5E_VIDEO_VARIANT must be current or historical' >&2; exit 2 ;;
esac

export ROS_MASTER_URI=http://127.0.0.1:11451
export GAZEBO_MASTER_URI=http://127.0.0.1:11452
export ROS_LOG_DIR="$out/ros-logs"
export PYTHONPATH="$video:$PYTHONPATH"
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

roslaunch "$launch" >"$out/launch.log" 2>&1 &
pids+=($!)
for _ in $(seq 180); do
    rosservice list 2>/dev/null | grep -q /controller_manager/switch_controller && break
    sleep 1
done

python3 "$video/stage.py" --pose "$pose" --frames "$out/frames" \
        --rod-axis z --max-update-rate "$rate" >"$out/stage.log" 2>&1 &
stage_pid=$!
pids+=($stage_pid)
for _ in $(seq 240); do
    grep -q RIG_SPAWNED "$out/stage.log" 2>/dev/null && break
    kill -0 $stage_pid 2>/dev/null || { echo "staging died:" >&2; cat "$out/stage.log" >&2; exit 1; }
    sleep 1
done
grep -q RIG_SPAWNED "$out/stage.log" || {
    echo "camera rig never spawned:" >&2; cat "$out/stage.log" >&2; exit 1; }
cat "$out/stage.log"

rostopic echo -p /ee_pose_ground_truth   >"$out/ee.csv"   2>/dev/null & pids+=($!)
rostopic echo -p /base_pose_ground_truth >"$out/base.csv" 2>/dev/null & pids+=($!)
sleep 3

# rospy.Time.now() reads zero until the first /clock message arrives, so a
# node that initialises and immediately asks for the time records a zero. Wait
# for the clock to be live first. The assembler does not depend on these - it
# derives each window from the base trace - but a log that says 0.000 for every
# group is a log that misleads whoever reads it next.
now_sim() {
    python3 - <<'PY'
import rospy
rospy.init_node("video_clock", anonymous=True, disable_signals=True)
while not rospy.is_shutdown() and rospy.Time.now().to_sec() == 0.0:
    rospy.sleep(0.05)
print("%.6f" % rospy.Time.now().to_sec())
PY
}

echo "group,start_sim,end_sim,condition,disturbance_begin,disturbance_end" >"$out/segments.csv"
for condition in "${conditions[@]}"; do
    for group in "${groups[@]}"; do
        begin=$(now_sim)
        log="$out/drive_${condition}_${group}.log"
        python3 "$here/video_drive.py" --group "$group" --condition "$condition" \
                --models "$models" --phase-slot "$slot" >"$log" 2>&1 || {
            echo "the $condition / $group drive did not finish" >&2; tail -20 "$log" >&2; exit 1; }
        record=$(awk '$1 == "DRIVE" && $2 == "DONE" {print $5 "," $6}' "$log")
        [[ -n "$record" ]] || { tail -20 "$log" >&2; exit 1; }
        finish=$(now_sim)
        echo "$group,$begin,$finish,$condition,$record" >>"$out/segments.csv"
        echo "recorded $condition / $group  $begin -> $finish"
        # The disturbance driver already includes a simulated post-roll.
        sleep "${UR5E_VIDEO_SETTLE_WALL:-12}"
    done
done

# The cameras render on the simulation clock, and if they fall behind the
# frames simply stop - leaving the group recorded last with no footage at all.
# That is silent unless it is checked for here.
count=$(ls "$out/frames/macro" 2>/dev/null | wc -l)
python3 - "$out" "$count" "$(( ${#groups[@]} * ${#conditions[@]} ))" <<'PY'
import csv, sys
root, count, groups = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
rows = list(csv.DictReader(open(root + "/base.csv")))
span = int(rows[-1]["%time"]) / 1e9 - int(rows[0]["%time"]) / 1e9
covered = count / 30.0
print("SESSION DONE: %d macro frames = %.1f s of footage for a %.1f s session, "
      "%d groups in one bringup" % (count, covered, span, groups))
if covered < span - 6.0:
    sys.exit("FRAMES SHORT: the cameras stopped %.1f s before the session did, "
             "so the group recorded last has no footage. Lower "
             "UR5E_VIDEO_UPDATE_RATE or record fewer groups per session."
             % (span - covered))
PY

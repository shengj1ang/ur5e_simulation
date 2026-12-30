#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Record one pane of the old-versus-best comparison, driven by a single tone.
#
#   record_tone.sh <out dir> <old|rigid|ship|best> <axis> <amplitude m> <frequency Hz> \
#                  <seconds> [pose] [cameras]
#
# `cameras` is a comma separated subset of wide,macro and defaults to both.
#
# UR5E_TONE_CONFIG points at a multisine YAML and replaces the single tone with
# the waveform in that file - see machine_drive.yaml, which is the fixed
# signature the current closed-loop grids are driven by. It works on every
# side, the baseline included: the stimulus is not part of what is being
# compared, both workspaces' disturbance nodes publish the same
# Float64MultiArray on /gantry_velocity_controller/command, and only today's
# node can read such a file, so that is the one that runs. Nothing in
# ~/ur5e_old_ws is edited or rebuilt for it.
# Each camera owes 30 frames a simulated second, and at the real-time factor the
# baseline needs the pair cannot render them all, so a segment records only the
# camera it is cut from.
#
# Why a single tone and not the machine multisine the current grids use: the
# baseline workspace has no multisine module, only the single-tone path of
# gantry_disturbance.py that was ported into it for the first comparison video.
# A pane the baseline cannot run is not a comparison, so the common waveform is
# the one both sides can be driven by, and it is injected by the same node, from
# the same launch file, with the same arguments on every pane.
#
# The four panes:
#
#   old    the 2026-11-18 baseline in ~/ur5e_old_ws, video_old.launch. Its arm
#          joints are positioned kinematically and its base p3d is hard-coded to
#          50 Hz, so this pane is two systems away from the others, not one
#          controller - see README.md, which says the same about the first video.
#   rigid  today's code on the plant the baseline has: video_new.launch's
#          three-axis rigid mount, and so the only like-for-like controller
#          comparison available. The six-axis compliant mount below is a
#          deliberately harder plant and its numbers are not the baseline's
#          to beat.
#   ship   the current code as every recent experiment ran it: six-axis
#          compliant mount, inertial feedforward at [1, 1, 1], and the PID's base
#          state from /gantry/base_odometry_fitted, whose 15-sample centred fit
#          lags the signal by 35 ms.
#   best   the same, with the PID reading /base_pose_ground_truth directly. The
#          widened machine grid measured this pair at 12.349 -> 7.563 mm, 28 of
#          28 trials better, and the feedback-only arm at 7.885 mm, which is
#          where almost all of that came from.
#
# ship and best differ in one rosparam and nothing else. The parameter is set
# between the bringup and pid_controller.launch, because PIDController reads the
# topic name once at construction; which topic it actually attached to is
# recorded in base-state-topic.txt rather than assumed.
set -eo pipefail

out=${1:?usage: record_tone.sh out old|rigid|ship|best axis amplitude frequency seconds [pose]}
side=${2:?}
axis=${3:-y}
amplitude=${4:-0.01}
frequency=${5:-3.0}
seconds=${6:-10}
pose=${7:-1st_reco_start}
cameras=${8:-wide,macro}

here=$(cd "$(dirname "$0")" && pwd)
rm -rf "$out"
mkdir -p "$out/frames"
out=$(cd "$out" && pwd)

source /opt/ros/noetic/setup.bash
case "$side" in
  old)        source "$HOME/ur5e_old_ws/devel/setup.bash" ;;
  rigid)      source "$HOME/ur5e_sim_ws/devel/setup.bash" ;;
  ship|best)  source "$HOME/ur5e_sim_ws/devel/setup.bash" ;;
  *) echo "side must be old, rigid, ship or best" >&2; exit 2 ;;
esac

export ROS_MASTER_URI=${UR5E_TONE_ROS_MASTER_URI:-http://127.0.0.1:11471}
export GAZEBO_MASTER_URI=${UR5E_TONE_GAZEBO_MASTER_URI:-http://127.0.0.1:11472}
export ROS_LOG_DIR="$out/ros-logs"
export PYTHONPATH="$here:$PYTHONPATH"
# Camera sensors need a GL context; :0 is the VM's SVGA3D device. gui:=false
# keeps the sensors offscreen, so nothing is drawn on the desktop.
export DISPLAY="${UR5E_VIDEO_DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
rate=${UR5E_VIDEO_UPDATE_RATE:-250}

pids=()
# Killing the recorded pids is not enough. roslaunch is given a short
# sigint/sigterm timeout and is itself SIGKILLed when it overruns, which leaves
# gzserver and rosmaster reparented to init, holding this recording's ports; a
# later pane then either waits on them forever or, worse, attaches to the stale
# master and records something that is not the configuration it claims. Every
# node of this pane carries its own ROS_LOG_DIR on its command line, so that
# path is an exact and self-limiting handle on the leftovers - it cannot match
# another pane's processes or an experiment's.
reap() {
    kill -INT "${pids[@]}" 2>/dev/null || true
    sleep 3
    kill -9 "${pids[@]}" 2>/dev/null || true
    pkill -f -- "$out/ros-logs" 2>/dev/null || true
    sleep 2
    pkill -9 -f -- "$out/ros-logs" 2>/dev/null || true
}
trap reap EXIT
trap 'exit 130' INT TERM

# Someone else's leftovers, from a pane that was killed before it could reap.
# Waiting them out is what cost an hour once; this says so instead.
if pgrep -x gzserver >/dev/null || pgrep -f "rosmaster --core -p ${ROS_MASTER_URI##*:}" >/dev/null; then
    echo "a Gazebo or a ROS master is already running on this machine:" >&2
    ps -eo pid,ppid,etime,cmd | grep -E "gzserver|rosmaster" | grep -v grep >&2
    echo "refusing to record on top of it - clear it first" >&2
    exit 4
fi

if [[ $side == old || $side == rigid ]]; then
    # The baseline and the three-axis rigid-mount bringup are the same shape:
    # one launch file that carries its own PID node, no six_dof spawner, and
    # nothing to set the base-state topic because PIDController's own default
    # is already /base_pose_ground_truth. rigid is today's code on the plant
    # the baseline has, which is the only like-for-like controller comparison
    # available - the six-axis compliant mount the recent work runs on is a
    # deliberately harder plant and its numbers are not the baseline's to beat.
    case "$side" in
        old)   launch="$here/video_old.launch" ;;
        rigid) launch="$here/video_new.launch" ;;
    esac
    roslaunch "$launch" >"$out/launch.log" 2>&1 &
    pids+=($!)
    six_dof=false
else
    setsid roslaunch --sigint-timeout=3 --sigterm-timeout=2 \
        "$(rospack find sim_bringup)/launch/with_moveit_new.launch" \
        gui:=false headless:=true use_rviz:=false \
        six_dof_gantry:=true joint_pid_gains:=true >"$out/launch.log" 2>&1 &
    pids+=($!)
    six_dof=true

    # Wait for the model through the simulator itself: the spawn service can
    # time out while the entity is still being installed.
    spawned=false
    for _ in $(seq 120); do
        kill -0 "${pids[0]}" 2>/dev/null || { echo "bringup died" >&2
                                              tail -30 "$out/launch.log" >&2; exit 1; }
        if timeout --kill-after=1 8 rosservice call /gazebo/get_model_state sim world \
             >"$out/spawn-check.log" 2>&1 && grep -q '^success: True' "$out/spawn-check.log"; then
            spawned=true; break
        fi
        sleep 1
    done
    $spawned || { echo "Gazebo did not spawn a model" >&2; exit 1; }

    case "$side" in
        ship) topic=/gantry/base_odometry_fitted ;;
        best) topic=/base_pose_ground_truth ;;
    esac
    rosparam set /gantry/pid_base_state_topic "$topic"

    pid_package=$(rospack find sim_pid_control)
    setsid roslaunch --sigint-timeout=3 --sigterm-timeout=2 \
        "$pid_package/launch/pid_controller.launch" \
        base_feedforward_mode:=six_dof \
        rotation_gate:=commanded \
        inertia_feedforward_gain:="[1.0, 1.0, 1.0]" \
        inertia_project_translation:="[x, y]" \
        PID_OVERRIDES_FILE:="$pid_package/config/pid_params_6dof_ff.yaml" \
        >"$out/pid.log" 2>&1 &
    pids+=($!)
fi

for _ in $(seq 180); do
    rosservice list 2>/dev/null | grep -q /controller_manager/switch_controller && break
    sleep 1
done
for _ in $(seq 120); do
    rostopic info /arm_joint_controller/follow_joint_trajectory/goal >/dev/null 2>&1 && break
    sleep 1
done

# Which topic the PID actually attached to. A pane that silently kept the
# launch file's default would otherwise be indistinguishable from its pair.
# The baseline has neither the parameter nor the fitted topic, so this is only
# asked of the panes it means something for; `|| true` because a missing topic
# makes rostopic exit non-zero, and pipefail would carry that into set -e.
{ echo "side=$side"
  if [[ $side == ship || $side == best ]]; then
      echo "parameter: $(rosparam get /gantry/pid_base_state_topic 2>&1 || true)"
      for t in /base_pose_ground_truth /gantry/base_odometry_fitted; do
          echo "--- rostopic info $t"
          { rostopic info "$t" 2>&1 || true; } | sed -n '/Subscribers/,$p'
      done
  else
      echo "no fitted odometry on this side: the three-axis bringup leaves"
      echo "PIDController at its own default, /base_pose_ground_truth, and the"
      echo "baseline has neither the parameter nor the fitted topic at all"
      echo "--- rostopic info /base_pose_ground_truth"
      { rostopic info /base_pose_ground_truth 2>&1 || true; } | sed -n '/Subscribers/,$p'
  fi; } >"$out/base-state-topic.txt" 2>&1

# The datum rod lies across the motion: a Y disturbance read against a
# vertical rod shows nothing.
case "$axis" in z) rod=y ;; *) rod=z ;; esac

# The six_dof bringup spawns the gantry controllers itself, so staging must not
# load the velocity one a second time; the baseline has no spawner and does.
gantry_state=load
[[ $six_dof == true ]] && gantry_state=running

python3 "$here/stage.py" --pose "$pose" --frames "$out/frames" \
        --rod-axis "$rod" --max-update-rate "$rate" --gantry "$gantry_state" \
        --cameras "$cameras" >"$out/stage.log" 2>&1 &
pids+=($!)
stage_pid=$!
for _ in $(seq 240); do
    grep -q RIG_SPAWNED "$out/stage.log" 2>/dev/null && break
    kill -0 $stage_pid 2>/dev/null || { echo "staging died:" >&2; cat "$out/stage.log" >&2; exit 1; }
    sleep 1
done
grep -q RIG_SPAWNED "$out/stage.log" || { echo "camera rig never spawned:" >&2
                                          cat "$out/stage.log" >&2; exit 1; }
cat "$out/stage.log"

rostopic echo -p /ee_pose_ground_truth   >"$out/ee.csv"   2>/dev/null & pids+=($!)
rostopic echo -p /base_pose_ground_truth >"$out/base.csv" 2>/dev/null & pids+=($!)
sleep 2

# The arm has to be at rest before the drive starts. On the six-axis compliant
# mount it is still moving for several simulated seconds after staging - the
# panes recorded before this had 0.8 s of lead-in and were still swinging
# 20 mm through it - and a pane recorded then measures the settling, not the
# disturbance. On the rigid mounts this passes on its first check.
settle=$(python3 - <<'EOF'
import collections

import numpy as np
import rospy
from nav_msgs.msg import Odometry

LIMIT = 0.30      # mm of peak excursion about the mean, over WINDOW
WINDOW = 1.0      # simulated seconds
BUDGET = 40.0     # give up after this much simulated time and say so

rospy.init_node("tone_settle", anonymous=True)
samples = collections.deque()


def record(message):
    place = message.pose.pose.position
    samples.append((rospy.Time.now().to_sec(), place.x, place.y, place.z))


rospy.Subscriber("/ee_pose_ground_truth", Odometry, record, queue_size=50)
while not rospy.is_shutdown() and rospy.Time.now().to_sec() == 0.0:
    rospy.sleep(0.1)
start = rospy.Time.now().to_sec()
passes, excursion = 0, float("nan")
while not rospy.is_shutdown():
    rospy.sleep(0.25)
    now = rospy.Time.now().to_sec()
    while samples and samples[0][0] < now - WINDOW:
        samples.popleft()
    if len(samples) >= 20:
        place = np.array([row[1:] for row in samples])
        excursion = 1000.0 * np.linalg.norm(place - place.mean(axis=0), axis=1).max()
        # Two in a row, so a single quiet instant between two swings does not
        # pass for rest.
        passes = passes + 1 if excursion < LIMIT else 0
        if passes >= 2:
            print("settled after %.1f s, peak excursion %.3f mm over the last %.1f s"
                  % (now - start, excursion, WINDOW))
            break
    if now - start > BUDGET:
        print("NOT SETTLED after %.1f s, peak excursion %.3f mm over the last %.1f s"
              % (now - start, excursion, WINDOW))
        break
EOF
)
echo "$settle"


config=${UR5E_TONE_CONFIG:-}
if [[ -n $config ]]; then
    [[ -r $config ]] || { echo "cannot read the waveform file $config" >&2; exit 2; }
    config=$(cd "$(dirname "$config")" && pwd)/$(basename "$config")
    # The file carries the whole waveform, its duration included, so the wait
    # is its own length rather than the single tone's.
    wait_for=$(python3 - "$config" "$seconds" <<'EOF'
import sys, yaml
c = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
total = float(c.get("ramp_up", 1.0)) + float(c["duration"]) + float(c.get("ramp_down", 1.0))
print("%.3f" % max(total, float(sys.argv[2])))
EOF
)
else
    wait_for=$seconds
fi

{ if [[ -n $config ]]; then
      echo "waveform=$config sha256=$(sha256sum "$config" | cut -d' ' -f1)"
      echo "duration=$wait_for pose=$pose"
  else
      echo "axis=$axis amplitude=$amplitude frequency=$frequency duration=$seconds pose=$pose"
  fi
  echo "settle: $settle"
  echo "side=$side six_dof=$six_dof update_rate=$rate cameras=$cameras"; } >"$out/pane.txt"

if [[ -n $config ]]; then
    # Today's generator, whichever arm is under test. The subshell sources
    # the current workspace on top of this pane's, so `sim_bringup` resolves
    # to the node that can read a multisine file; ROS_MASTER_URI and
    # ROS_LOG_DIR are inherited, so it joins this pane's own master and is
    # torn down with it.
    ( source /opt/ros/noetic/setup.bash
      source "$HOME/ur5e_sim_ws/devel/setup.bash"
      exec roslaunch sim_bringup gantry_disturbance.launch \
          six_dof_gantry:="$six_dof" config:="$config" ) >"$out/disturbance.log" 2>&1 &
else
    roslaunch sim_bringup gantry_disturbance.launch \
        six_dof_gantry:="$six_dof" \
        axis:="$axis" amplitude:="$amplitude" frequency:="$frequency" \
        duration:="$seconds" ramp:=1.0 >"$out/disturbance.log" 2>&1 &
fi
pids+=($!)

# Simulated time runs slower than wall time here, so wait on the clock that
# matters. rospy.Time.now() reads zero until the first /clock arrives.
python3 - "$wait_for" <<'PY'
import sys, rospy
rospy.init_node("tone_timer", anonymous=True)
target = float(sys.argv[1]) + 4.0
while not rospy.is_shutdown() and rospy.Time.now().to_sec() == 0.0:
    rospy.sleep(0.1)
start = rospy.Time.now()
while not rospy.is_shutdown() and (rospy.Time.now() - start).to_sec() < target:
    rospy.sleep(0.2)
print("waited %.1f simulated seconds" % (rospy.Time.now() - start).to_sec(), flush=True)
PY

sleep 1
# A camera this pane did not spawn has no directory, and `ls` on a missing one
# exits non-zero; under pipefail that takes the whole script down one line
# before it reports what it recorded. Swallow it inside the pipeline.
count_frames() { { ls "$1" 2>/dev/null || true; } | wc -l; }
wide=$(count_frames "$out/frames/wide")
macro=$(count_frames "$out/frames/macro")
echo "RECORDED $(basename "$out") [$side] cameras=$cameras: $wide wide, $macro macro frames"

# Gazebo numbers saved frames with a plain counter, so "frame N is at
# RIG_SPAWNED + N/30 simulated seconds" - the whole basis for lining two panes
# up - holds only while no frame is dropped. A sensor that cannot keep up does
# not report anything; it simply renders fewer frames. The only way to know is
# to count them against the simulated time the rig was alive for.
python3 - "$out" "$cameras" <<'PY'
import glob, re, sys
from pathlib import Path

pane = Path(sys.argv[1])
spawn = float(re.search(r"RIG_SPAWNED sim_time=([\d.]+)",
                        (pane / "stage.log").read_text()).group(1))
rows = [line for line in (pane / "base.csv").read_text().splitlines() if line[:1].isdigit()]
span = int(rows[-1].split(",")[0]) / 1e9 - spawn
owed = span * 30.0
for camera in [name for name in sys.argv[2].split(",") if name]:
    have = len(glob.glob(str(pane / "frames" / camera / "*.jpg")))
    print("COVERAGE %-5s %4d frames for %.2f s of simulated time (%.0f owed, %.1f%%)"
          % (camera, have, span, owed, 100.0 * have / owed))
    if have < 0.98 * owed:
        sys.exit("FRAMES DROPPED: the %s camera rendered %d of the %.0f frames it "
                 "owed, so a frame number no longer gives a simulated instant and "
                 "the panes cannot be aligned. Lower UR5E_VIDEO_UPDATE_RATE and "
                 "record this pane again." % (camera, have, owed))
PY
grep -E "RIG_SPAWNED|PHYSICS|CENTRE_OFFSET_MM" "$out/stage.log" || true
cat "$out/base-state-topic.txt"

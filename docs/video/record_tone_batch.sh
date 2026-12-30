#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Record the panes of the old-versus-best comparison, one Gazebo at a time.
#
#   record_tone_batch.sh [side ...]     default: ship old
#
# One waveform for every pane, given here once so no pane can be recorded
# against a different one: base Y, 10 mm, 3 Hz, 10 s, pose 1st_reco_start.
# 10 mm at 3 Hz is 0.188 m/s and 3.55 m/s^2 of base motion, which keeps it
# inside the same envelope the machine grid drives (0.20 m/s peak, 4 m/s^2 cap)
# and away from the shoulder_pan servo mode at 1.954 Hz.
set -u

HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$HERE/out
AXIS=y
AMPLITUDE=0.01
FREQUENCY=3.0
SECONDS_OF_DRIVE=10
POSE=1st_reco_start
export UR5E_VIDEO_UPDATE_RATE=${UR5E_VIDEO_UPDATE_RATE:-120}

sides=("$@")
[[ ${#sides[@]} -eq 0 ]] && sides=(ship old)

mkdir -p "$OUT"
for side in "${sides[@]}"; do
    pane=$OUT/tone_$side
    if [[ -d $pane/frames/wide ]] && [[ $(ls "$pane/frames/wide" 2>/dev/null | wc -l) -gt 0 ]]; then
        echo "=== $(date +%H:%M:%S) tone_$side already recorded, skipping"
        continue
    fi
    # Never contend with an experiment's Gazebo, or with the previous pane's.
    for _ in $(seq 240); do
        pgrep -x gzserver >/dev/null || break
        sleep 15
    done
    echo "=== $(date +%H:%M:%S) recording tone_$side"
    bash "$HERE/record_tone.sh" "$pane" "$side" "$AXIS" "$AMPLITUDE" \
         "$FREQUENCY" "$SECONDS_OF_DRIVE" "$POSE" \
         >"$OUT/tone_$side.log" 2>&1 \
        && echo "--- ok: $(tail -3 "$OUT/tone_$side.log" | head -1)" \
        || { echo "--- FAILED tone_$side"; tail -15 "$OUT/tone_$side.log"; }
done
echo "=== $(date +%H:%M:%S) done"

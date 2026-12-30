#!/bin/bash
# The three videos: record the panes, two at a time, then put them together.
#   record_all.sh <out dir> [x10 x1_wide x1]
# x10      ten times the rocking, the whole robot
# x1_wide  the rocking of the real robot, the whole robot
# x1       the rocking of the real robot, the gripper close up
# The numbers on the end cards are typed into video/*.json by hand.
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$(realpath -m "$1"); shift
mkdir -p "$OUT"
for video in ${@:-x10 x1_wide x1}; do
    case $video in x1) view=macro ;; *) view=wide ;; esac
    motion=${video%_wide}
    for side in off:11751 on:11753; do
        bash "$HERE/record.sh" "$OUT/${video}_${side%:*}" "$HERE/cases/video.yaml" "${motion}_${side%:*}" $view ${side#*:} 0.2 &
        sleep 5
    done
    wait
    grep -H RECORDED "$OUT/$video"_o*/record.log
    python3 "$HERE/assemble.py" "$HERE/video/$video.json" "$OUT"
done

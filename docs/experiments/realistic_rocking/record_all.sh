#!/bin/bash
# Record the four panes, two at a time, then assemble both videos.
#   record_all.sh <out dir> [real time factor]
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=$(realpath -m "$1"); FACTOR=${2:-0.2}
pane() { bash "$HERE/record.sh" "$OUT/$1" "$HERE/cases/video.yaml" "$1" "$2" "$3" "$FACTOR"; }
mkdir -p "$OUT"
for scale in x10:wide x1:macro; do
    name=${scale%:*}; view=${scale#*:}
    pane "${name}_off" "$view" 11751 & sleep 5; pane "${name}_on" "$view" 11753 & wait
done
grep -H RECORDED "$OUT"/*/record.log

#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Recheck cells with a high pre-disturbance error. Each attempt starts a fresh world.
set -eo pipefail
out=${1:?experiment output}
runner=${2:?six-axis launch script}
here=$(cd "$(dirname "$0")" && pwd)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export UR5E_STAGE4_VERIFIER="$here/compare_combinations.py"
export UR5E_STAGE4_ROTATION_GATE=commanded
export UR5E_STAGE4_MODEL="/opt/ros/noetic/bin/xacro $here/combination_carriage.xacro"

mapfile -t seeds < <(python3 -c 'import json,sys; print(*json.load(open(sys.argv[1]))["seeds"], sep=chr(10))' "$out/draw.json")
mkdir "$out/rechecks"
python3 - "$out" <<'PY'
import csv
import sys
from pathlib import Path

out = Path(sys.argv[1])
with (out / "summary" / "trials.csv").open() as stream:
    affected = [row for row in csv.DictReader(stream) if float(row["pre_roll_rms_mm"]) > 3.0]
keys = ("mode", "case", "estimator", "residual")
(out / "rechecks" / "queue.txt").write_text(
    "".join(" ".join(row[field] for field in keys) + "\n" for row in affected))
PY

while read -r mode case estimator residual; do
    name=${mode}__${case}__${estimator}__${residual}
    for attempt in 1 2; do
        root="$out/rechecks/$name/$attempt"
        mkdir -p "$root"
        if [[ $attempt == 1 ]]; then
            export UR5E_STAGE4_ROS_MASTER_URI=http://127.0.0.1:11551
            export UR5E_STAGE4_GAZEBO_MASTER_URI=http://127.0.0.1:11552
        else
            export UR5E_STAGE4_ROS_MASTER_URI=http://127.0.0.1:11553
            export UR5E_STAGE4_GAZEBO_MASTER_URI=http://127.0.0.1:11554
        fi
        echo "START $name attempt $attempt"
        if bash "$runner" "$root" "$mode" --models "$out/models" --seeds "${seeds[@]}" \
            --only-cell "$case" "$estimator" "$residual" >"$root/driver.log" 2>&1; then
            if python3 - "$root/$mode/trials.csv" <<'PY'
import csv
import sys

with open(sys.argv[1]) as stream:
    row = next(csv.DictReader(stream))
quiet = float(row["pre_roll_rms_mm"])
print(f"Pre-roll RMS: {quiet:.3f} mm")
raise SystemExit(0 if quiet <= 3.0 else 1)
PY
            then
                echo "ACCEPT $name"
                break
            fi
        else
            tail -n 12 "$root/driver.log"
        fi
    done
done <"$out/rechecks/queue.txt"
echo RECHECKS_COMPLETE

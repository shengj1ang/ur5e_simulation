#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Record every pane the three scheme comparisons need, one bringup per pane.
#
#   record_schemes_batch.sh <out root> [pane name ...]
#
# Seven panes cover three comparisons because two configurations appear in two
# comparisons each, and reusing the footage is the point: the column that says
# "N_p on, inertial feedforward off" in the outer-loop comparison and the column
# that says the same in the inertial comparison are then one recording with one
# number, not two runs that can disagree by the harness' own millimetre of
# run-to-run scatter.
#
#   p1  no_np  off      none     translation_1   optimised world-frame feedback
#   p2  np     off      none     translation_1   + outer translational N_p
#   p3  np     six_dof  none     translation_1   + six-axis inertial at [1,1,1]
#   p4  np     six_dof  ridge    translation_1   + ridge residual
#   p5  np     six_dof  mlp128   translation_1   + MLP-128 residual
#   p6  np     off      none     mixed_1         p2's scheme, with base rotation
#   p7  np     six_dof  none     mixed_1         p3's scheme, with base rotation
#
# Every pane runs the same Y waveform of the reported band-limited comparison:
# case translation_1, phase seed 1154169960, a five-tone random-phase multisine
# over 0.58 to 3.61 Hz at 0.20 m/s peak, 10 s. mixed_1 is that same waveform
# with the three-axis rotational multisine added, seed and all. The pose, the
# payload, the torque-limited joint servo and the 200 Hz base observation are
# whatever record_scheme.sh fixes them to, which is the experiment's own.
#
# A pane that finished is marked with `done` and skipped on a rerun, so a batch
# that dies at pane five is resumed by running it again. Naming panes on the
# command line records only those.
set -eo pipefail

root=${1:?usage: record_schemes_batch.sh out-root [pane ...]}
shift || true
mkdir -p "$root"
root=$(cd "$root" && pwd)
here=$(cd "$(dirname "$0")" && pwd)

PANES=(
    "p1_feedback_only|no_np|off|none|translation_1"
    "p2_np|np|off|none|translation_1"
    "p3_np_six_dof|np|six_dof|none|translation_1"
    "p4_np_six_dof_ridge|np|six_dof|ridge|translation_1"
    "p5_np_six_dof_mlp128|np|six_dof|mlp128|translation_1"
    "p6_np_mixed|np|off|none|mixed_1"
    "p7_np_six_dof_mixed|np|six_dof|none|mixed_1"
)

wanted=("$@")
selected() {
    [[ ${#wanted[@]} -eq 0 ]] && return 0
    local name
    for name in "${wanted[@]}"; do [[ $name == "$1" ]] && return 0; done
    return 1
}

failed=()
for entry in "${PANES[@]}"; do
    IFS='|' read -r name profile mode residual case_name <<<"$entry"
    selected "$name" || continue
    if [[ -f "$root/$name/done" ]]; then
        echo "=== $(date +%H:%M:%S) $name already recorded, skipping"
        continue
    fi
    echo "=== $(date +%H:%M:%S) $name  $profile / $mode / $residual / $case_name"
    if bash "$here/record_scheme.sh" "$root/$name" "$profile" "$mode" \
            "$residual" "$case_name"; then
        touch "$root/$name/done"
        echo "--- ok"
    else
        failed+=("$name")
        echo "--- FAILED $name"
    fi
done

echo "=== $(date +%H:%M:%S) batch done"
if [[ ${#failed[@]} -gt 0 ]]; then
    echo "panes that failed and have to be recorded again: ${failed[*]}" >&2
    exit 1
fi

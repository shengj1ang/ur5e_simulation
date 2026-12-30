#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# Scan the rotation weight at the commanded gate, on one seed, one point at a
# time.
#
#   run_gain_sweep.sh <output root> <seed> [--gains G...] [--cases NAME...]
#
# WHY THIS IS NOT run_stage5_sweep.sh --modes
#
# That script runs a list of variants against one shared manifest, and every
# variant in the list is a different controller setting. A weight scan is the
# opposite shape: one variant, `six_dof_tuned`, run repeatedly at different
# weights. Its points are not variants and must not be labelled as if they
# were, because `analyze_stage5.py` pairs variants and would be asked to pair
# six readings of the same one.
#
# So each point gets its own output root and is analysed on its own, while all
# of them read ONE manifest written here. The manifest is the thing that has to
# be shared: `cases_stage5.py` is deterministic in the seed, so rebuilding it
# per point would give the same bytes, but sharing one file makes that a fact
# on disk rather than an argument - and `verify_stage5_batch.py` re-hashes
# every waveform against it before launching, so a point that somehow read a
# different stimulus stops instead of being averaged in.
#
# Layout under the output root:
#
#   manifest/seed-<n>/        the waveform YAMLs, written once, read by all
#   gain-<g>/block-<n>/six_dof_tuned/   one point
#   gain-sweep.log            one line per point, with its exit status
#
# Long. Start it detached and poll the log:
#
#   ssh ur5e-vm 'nohup bash .../run_gain_sweep.sh \
#     /home/administrator/ur5e_sim_ws/experiment_results/gate_gain 60241 \
#     > /home/administrator/ur5e_sim_ws/experiment_results/gate_gain_nohup.log 2>&1 &'
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)

root=${1:?output root}
seed=${2:?seed}
shift 2
gains=()
cases=()
target=gains
while (($#)); do
    case "$1" in
        --gains) target=gains ;;
        --cases) target=cases ;;
        *) case "$target" in
               gains) gains+=("$1") ;;
               cases) cases+=("$1") ;;
           esac ;;
    esac
    shift
done
# 1.0 is the shipped weight and is included so the scan contains the point the
# gate fix was measured at; 0 leaves the tool and link increments off entirely
# and is the floor the scan is read against.
((${#gains[@]})) || gains=(0 0.25 0.5 0.75 1.0 1.25)
# Only a case that OPENS the commanded gate can respond to the weight. Under
# that gate a case with no commanded rotation carries no tool, field or tilt
# torque at all - measured, exactly 0.0000 N*m on zero, trans_xyz and
# pulse_trans - so sweeping the weight over those cases scans a term that is
# not there. mixed is the workload of interest; rpy and pulse_rot are the other
# two gate-open shapes and are carried as guards. zero is kept as a null check:
# the weight must not move it, and if it does, the gate leaked.
((${#cases[@]})) || cases=(zero mixed rpy pulse_rot)

mkdir -p "$root"
root=$(cd "$root" && pwd)
log="$root/gain-sweep.log"
say() { printf '%s  %s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$*" | tee -a "$log"; }

manifest="$root/manifest/seed-$seed"
say "gain sweep starts: seed $seed, gains ${gains[*]}, cases ${cases[*]}"
python3 "$here/cases_stage5.py" --write "$manifest" --seed "$seed" \
    --cases "${cases[@]}" | tee -a "$log"

failed=0
for gain in "${gains[@]}"; do
    block="$root/gain-$gain/block-$seed"
    mkdir -p "$block"
    shared="$block/shared.yaml"
    # Each point latches and is scored against its own handover pose, as every
    # variant does - see THE TARGET in verify_stage5_batch.py. The shared file
    # is written so the point records what it measured, not so another point
    # holds it.
    extra=(--write-shared "$shared" --cases "${cases[@]}")
    if [[ -n ${UR5E_STAGE5_RECOVER_TOLERANCE:-} ]]; then
        extra+=(--recover-tolerance "$UR5E_STAGE5_RECOVER_TOLERANCE")
    fi
    say "gain $gain starting"
    if UR5E_STAGE5_ROTATION_GAIN="$gain" \
       bash "$here/run_stage5_batch.sh" "$block" six_dof_tuned "$manifest" \
            "${extra[@]}"; then
        say "gain $gain ok"
    else
        status=$?
        failed=$((failed+1))
        say "gain $gain FAILED with status $status"
    fi
    sleep 5
done
say "gain sweep done, $failed point(s) failed"
exit $((failed > 0))

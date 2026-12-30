#!/usr/bin/env bash
# Needs commit ac56323: uses controller interfaces since removed from sim_control/.
# The whole Stage 5 sweep: every seed block, every mode, in one command.
#
#   run_stage5_sweep.sh <output root> [--seeds N...] [--cases NAME...] [--modes M...]
#
# Per seed block it writes the waveform manifest once, runs `off` first to
# latch the shared conditions, then `legacy` and `six_dof` against that same
# file. Each mode gets its own fresh Gazebo instance; a mode that dies is
# recorded and the sweep carries on, because the modes that did run are still
# a usable paired comparison for the cases they reached.
#
# Layout under the output root:
#
#   manifest/seed-<n>/        the waveform YAMLs and manifest.yaml for a block
#   block-<n>/shared.yaml     the pinned target the three modes all hold
#   block-<n>/<mode>/         that mode run: summary, raw traces, logs
#   sweep.log                 one line per mode run, with its exit status
#
# Long. Start it detached and poll the log:
#
#   ssh ur5e-vm 'nohup bash .../run_stage5_sweep.sh /home/administrator/ur5e_sim_ws/experiment_results/stage5 \
#     > /home/administrator/ur5e_sim_ws/experiment_results/stage5_nohup.log 2>&1 &'
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)

root=${1:?output root}
shift || true
seeds=()
cases=()
modes=()
target=seeds
while (($#)); do
    case "$1" in
        --seeds) target=seeds ;;
        --cases) target=cases ;;
        --modes) target=modes ;;
        *) case "$target" in
               seeds) seeds+=("$1") ;;
               cases) cases+=("$1") ;;
               modes) modes+=("$1") ;;
           esac ;;
    esac
    shift
done
if ((${#seeds[@]} == 0)); then
    # The seeds cases_stage5.py writes down: Stage 4's, then the held-out two.
    mapfile -t seeds < <(python3 -c '
import importlib.util, pathlib
path = pathlib.Path("'"$here"'")/"cases_stage5.py"
spec = importlib.util.spec_from_file_location("cases_stage5", path)
module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
print("\n".join(str(seed) for seed in module.SEEDS))')
fi
((${#modes[@]})) || modes=(off legacy six_dof)

mkdir -p "$root"
root=$(cd "$root" && pwd)
log="$root/sweep.log"
say() { printf '%s  %s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$*" | tee -a "$log"; }

say "sweep starts: seeds ${seeds[*]}, modes ${modes[*]}, cases ${cases[*]:-all}"
failed=0
for seed in "${seeds[@]}"; do
    manifest="$root/manifest/seed-$seed"
    block="$root/block-$seed"
    shared="$block/shared.yaml"
    mkdir -p "$block"
    # Written once per block and then read, never rewritten, by all three
    # modes. verify_stage5_batch.py re-hashes every file it launches against
    # manifest.yaml, so a stale or edited waveform stops that case rather
    # than quietly running a different experiment.
    # An explicit if rather than ${cases[@]+...}: whether set -e fires on a
    # failing left operand of && is subtle, and this script runs unattended
    # for an hour.
    if ((${#cases[@]})); then
        python3 "$here/cases_stage5.py" --write "$manifest" --seed "$seed" \
            --cases "${cases[@]}" | tee -a "$log"
    else
        python3 "$here/cases_stage5.py" --write "$manifest" --seed "$seed" | tee -a "$log"
    fi

    for mode in "${modes[@]}"; do
        extra=()
        # The first mode records its conditions and the rest compare against
        # them, but nobody *holds* them: every mode latches and is scored
        # against its own handover pose. Holding another instance's pose was
        # measured to add a standing error of 7.8 mm for 2.1 mm of settling
        # difference - see THE TARGET in verify_stage5_batch.py. Set
        # UR5E_STAGE5_PIN_TARGET=1 to reproduce that.
        if [[ -f $shared ]]; then
            extra+=(--shared "$shared")
            [[ -n ${UR5E_STAGE5_PIN_TARGET:-} ]] && extra+=(--pin-target)
        else
            extra+=(--write-shared "$shared")
        fi
        if ((${#cases[@]})); then
            extra+=(--cases "${cases[@]}")
        fi
        # Typed pass-throughs for the re-home settle parameters, so they can
        # be tuned without editing a default. Named individually rather than
        # splicing an arbitrary string, which would word-split. Written as
        # ifs for the same reason the cases check above is: this runs
        # unattended under set -e.
        if [[ -n ${UR5E_STAGE5_RAMP:-} ]]; then
            extra+=(--rehome-ramp "$UR5E_STAGE5_RAMP")
        fi
        if [[ -n ${UR5E_STAGE5_SETTLE:-} ]]; then
            extra+=(--rehome-settle-tolerance "$UR5E_STAGE5_SETTLE")
        fi
        if [[ -n ${UR5E_STAGE5_SETTLE_DEADLINE:-} ]]; then
            extra+=(--rehome-settle "$UR5E_STAGE5_SETTLE_DEADLINE")
        fi
        if [[ -n ${UR5E_STAGE5_UNREST:-} ]]; then
            extra+=(--unrest-tolerance "$UR5E_STAGE5_UNREST")
        fi
        # One recovery tolerance across every variant of a comparison - see
        # --recover-tolerance in verify_stage5_batch.py for why a per-run
        # default would measure the quiet floor instead of the recovery.
        if [[ -n ${UR5E_STAGE5_RECOVER_TOLERANCE:-} ]]; then
            extra+=(--recover-tolerance "$UR5E_STAGE5_RECOVER_TOLERANCE")
        fi
        if [[ -n ${UR5E_STAGE5_RECOVER_HOLD:-} ]]; then
            extra+=(--recover-hold "$UR5E_STAGE5_RECOVER_HOLD")
        fi
        if [[ -n ${UR5E_STAGE5_RECOVER_WINDOW:-} ]]; then
            extra+=(--recover-window "$UR5E_STAGE5_RECOVER_WINDOW")
        fi
        say "seed $seed mode $mode starting"
        if bash "$here/run_stage5_batch.sh" "$block" "$mode" "$manifest" "${extra[@]}"; then
            say "seed $seed mode $mode ok"
        else
            status=$?
            failed=$((failed+1))
            say "seed $seed mode $mode FAILED with status $status"
        fi
        # Let the ports and the physics process go before the next instance.
        sleep 5
    done
done
say "sweep done, $failed mode run(s) failed"
exit $((failed > 0))

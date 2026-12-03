#!/usr/bin/env bash
# Phase 8 M3: robustness of the tracking controllers to MODEL MISMATCH, and sensitivity of the
# baselines to their gains. One plant condition = one tracking_benchmark PROCESS; conditions run as
# parallel processes (inside a process the MPC's CasADi calls are serialised for thread safety).
#
#   run_phase8_m3.sh [OUT_DIR] [PROCESSES] [THREADS_PER_PROCESS] [SEEDS]
#   defaults:         docs/results/phase8_m3  8  4  30
#
# Then: analyze_m3.py OUT_DIR
set -eo pipefail
OUT=${1:-docs/results/phase8_m3}
PROCS=${2:-8}
THREADS=${3:-4}
SEEDS=${4:-30}
B=${AV_CONTROL_LIB:-$(ros2 pkg prefix av_control)/lib/av_control}
mkdir -p "$OUT"

# name | benchmark arguments. Plant: --speed-tau (speed-loop lag), --steer-tau (steering lag),
# --delay (transport delay); --model-speed-tau 0 = the controllers are NOT told the speed lag.
# Nobody models steering lag or delay. "combined" is a plausible Gazebo-like vehicle.
COMB="--speed-tau 0.3 --steer-tau 0.1 --delay 0.1"
CONDITIONS="
nominal|
lag015_told|--speed-tau 0.15
lag030_told|--speed-tau 0.3
lag050_told|--speed-tau 0.5
lag015_untold|--speed-tau 0.15 --model-speed-tau 0
lag030_untold|--speed-tau 0.3 --model-speed-tau 0
lag050_untold|--speed-tau 0.5 --model-speed-tau 0
steer010|--steer-tau 0.1
steer020|--steer-tau 0.2
delay005|--delay 0.05
delay010|--delay 0.1
delay015|--delay 0.15
combined|$COMB
pp_lt05_nominal|--controllers pure_pursuit --pp-lookahead-time 0.5
pp_lt12_nominal|--controllers pure_pursuit --pp-lookahead-time 1.2
pp_lmin2_nominal|--controllers pure_pursuit --pp-lookahead-min 2
pp_lmin5_nominal|--controllers pure_pursuit --pp-lookahead-min 5
st_k05_nominal|--controllers stanley --stanley-k 0.5
st_k2_nominal|--controllers stanley --stanley-k 2
st_k4_nominal|--controllers stanley --stanley-k 4
pp_lt05_combined|--controllers pure_pursuit --pp-lookahead-time 0.5 $COMB
pp_lt12_combined|--controllers pure_pursuit --pp-lookahead-time 1.2 $COMB
pp_lmin2_combined|--controllers pure_pursuit --pp-lookahead-min 2 $COMB
pp_lmin5_combined|--controllers pure_pursuit --pp-lookahead-min 5 $COMB
st_k05_combined|--controllers stanley --stanley-k 0.5 $COMB
st_k2_combined|--controllers stanley --stanley-k 2 $COMB
st_k4_combined|--controllers stanley --stanley-k 4 $COMB
"

JOBS="$OUT/jobs.txt"
: > "$JOBS"
N=0
while IFS='|' read -r name args; do
  [ -z "$name" ] && continue
  echo "$B/tracking_benchmark --seeds $SEEDS --threads $THREADS --label $name $args --csv $OUT/$name.csv > $OUT/$name.log 2>&1 && echo \"done   $name\" || echo \"FAILED $name (see $OUT/$name.log)\"" >> "$JOBS"
  N=$((N + 1))
done <<< "$CONDITIONS"

echo "M3: $N conditions, $PROCS processes x $THREADS threads, $SEEDS seeds -> $OUT"
START=$(date +%s)
xargs -d '\n' -P "$PROCS" -I{} bash -c "{}" < "$JOBS"   # -d: no quote processing
echo "elapsed $(( $(date +%s) - START )) s"

missing=0
while IFS='|' read -r name args; do
  [ -z "$name" ] && continue
  if ! grep -q "^wrote" "$OUT/$name.log" 2>/dev/null; then
    echo "MISSING: $name"; missing=$((missing + 1))
  fi
done <<< "$CONDITIONS"
[ "$missing" -eq 0 ] && echo "all $N conditions complete" || { echo "$missing conditions incomplete"; exit 1; }

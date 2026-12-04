#!/usr/bin/env bash
# Phase 10 M3: clean-checkout reproduction check. Follows docs/REPRODUCING.md only:
#   fresh clone of the repository (from GitHub) into a new folder, build and unit tests in a clean
#   environment (nothing from an existing workspace is sourced), then the bold benchmarks of
#   REPRODUCING.md section 2 re-run and compared field by field with the committed results.
# It never touches an existing workspace. Report: $DIR/check_report.txt
# Usage:  bash tools/clean_checkout_check.sh          (from anywhere; ~1 h, mostly the benchmarks)
# Options: DIR=/tmp/av_clean_$USER  REPO=<git url>  REF=main  THREADS=16  SKIP_BENCH=1 (build + tests only)
set -u
DIR=${DIR:-/tmp/av_clean_$USER}
REPO=${REPO:-https://github.com/munavirzaman-git/risk-aware-ackermann-planning.git}
REF=${REF:-main}
THREADS=${THREADS:-16}
SKIP_BENCH=${SKIP_BENCH:-0}
LOG="$DIR/check_report.txt"
exec 9> "/tmp/av_clean_check_${USER}.lock"   # one check at a time (M3: started twice, the second deleted the first's folder)
flock -n 9 || { echo "ERROR: another clean_checkout_check.sh of $USER is running"; exit 1; }
rm -rf "$DIR" && mkdir -p "$DIR" || exit 1
say() { echo "$*" | tee -a "$LOG"; }

say "=== clean-checkout check $(date -Is) on $(hostname)"
git clone -q "$REPO" "$DIR/ws" && git -C "$DIR/ws" checkout -q "$REF" || { say "FAIL: clone"; exit 1; }
say "commit: $(git -C "$DIR/ws" log --oneline -1)"

# A clean environment: only HOME, USER, PATH basics; ROS and CasADi set up exactly as REPRODUCING.md says.
CASADI_LIB=$(dirname "$(find "$HOME/opt" -name 'libcasadi.so' -print -quit 2>/dev/null)" 2>/dev/null)
METIS_LIB=$(dirname "$(find "$HOME/opt" -name 'libmetis.so*' -print -quit 2>/dev/null)" 2>/dev/null)
PLUGIN_LIB=$(dirname "$(find "$HOME/opt" -name 'libcasadi_nlpsol_ipopt.so' -print -quit 2>/dev/null)" 2>/dev/null)
run_clean() {   # $1 = command string, run in the clean workspace
  env -i HOME="$HOME" USER="$USER" LANG=C.UTF-8 TERM=dumb PATH=/usr/local/bin:/usr/bin:/bin \
    LD_LIBRARY_PATH="$CASADI_LIB:$PLUGIN_LIB:$METIS_LIB" \
    bash --noprofile --norc -c "cd '$DIR/ws' && source /opt/ros/jazzy/setup.bash && $1"
}

T0=$(date +%s)
say "--- build (colcon build --symlink-install, RelWithDebInfo)"
if run_clean "colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo" > "$DIR/build.log" 2>&1; then
  say "build OK: $(grep -E '^Summary' "$DIR/build.log") ($(( $(date +%s) - T0 )) s)"
else
  say "FAIL: build (see $DIR/build.log):"; grep -E "error|Failed" "$DIR/build.log" | head -10 | tee -a "$LOG"; exit 1
fi

T0=$(date +%s)
say "--- unit tests (colcon test)"
run_clean "colcon test > '$DIR/test.log' 2>&1; colcon test-result --verbose > '$DIR/test_result.log' 2>&1"
say "tests: $(tail -1 "$DIR/test_result.log") ($(( $(date +%s) - T0 )) s)"
grep -E "^Summary|failure|error" "$DIR/test_result.log" | head -5 | tee -a "$LOG"

[ "$SKIP_BENCH" = 1 ] && { say "=== benchmarks skipped (SKIP_BENCH=1)"; exit 0; }

OUT="$DIR/rerun"; mkdir -p "$OUT"
FAILED=0
bench() {   # $1 label, $2 command (in the clean workspace, with install/setup.bash), $3.. "committed:rerun" pairs
  local label=$1 cmd=$2; shift 2
  local t0; t0=$(date +%s)
  say "--- $label"
  if ! run_clean "source install/setup.bash && $cmd" > "$OUT/${label}.log" 2>&1; then
    say "FAIL: $label did not run (see $OUT/${label}.log)"; tail -5 "$OUT/${label}.log" | tee -a "$LOG"; FAILED=1; return
  fi
  say "ran in $(( $(date +%s) - t0 )) s"
  for pair in "$@"; do
    python3 "$DIR/ws/tools/compare_results.py" "$DIR/ws/docs/results/${pair%%:*}" "$OUT/${pair##*:}" 2>&1 | tee -a "$LOG"
    [ "${PIPESTATUS[0]}" = 0 ] || FAILED=1
  done
}
bench phase9_safety_replay \
  "ros2 run av_control safety_replay --threads $THREADS --csv '$OUT/p9.csv' --faults-csv '$OUT/p9f.csv'" \
  phase9_m2_plans.csv:p9.csv phase9_m2_faults.csv:p9f.csv
bench phase8_tracking_benchmark \
  "ros2 run av_control tracking_benchmark --seeds 30 --threads $THREADS --mpc-v1 --csv '$OUT/p8.csv'" \
  phase8_m2_tracking.csv:p8.csv
bench phase7_risk_experiment \
  "ros2 run av_local_planning risk_experiment --threads $THREADS --csv '$OUT/p7.csv'" \
  phase7_m3b_experiment.csv:p7.csv

say "--- figures from the committed results (tools/make_figures.py)"
( cd "$DIR/ws" && python3 tools/make_figures.py > "$OUT/figures.log" 2>&1 ) && \
  git -C "$DIR/ws" diff --quiet -- docs/results/key_results.md && say "key_results.md regenerated identically" || \
  { say "DIFFERENT: key_results.md (git diff in $DIR/ws)"; FAILED=1; }

say "=== $( [ $FAILED = 0 ] && echo 'ALL IDENTICAL' || echo 'DIFFERENCES FOUND (see above)' ) $(date -Is)"
exit $FAILED

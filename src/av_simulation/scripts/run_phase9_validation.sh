#!/usr/bin/env bash
# Phase 9 M3: clean Gazebo runs WITH the trajectory validator between planner and controller
# (planner -> /local_planning/trajectory -> validator -> /safety/trajectory -> controller).
# Same scenarios and settings as the Phase 8 M4 runs (MPC v2, pose-age compensation on by default), so the
# tracking results can be compared with Phase 8; the question here is: 0 false vetoes, and what the
# validator adds (validation time per plan, age of a plan when it reaches the validator).
#   -> docs/results/${TAG}_gazebo.csv         (road_run_monitor, as Phase 8)
#   -> docs/results/${TAG}_safety.csv         (validator statistics: plans, forwarded, veto, timings)
# Usage:  bash ~/autonomous_vehicle_ws/src/av_simulation/scripts/run_phase9_validation.sh
# Options: GUI=true, CONTROLLERS="mpc", ROADS="...", TRAFFIC="..." (empty = skip), TAG=phase9_m3,
#          POSE_AGE_COMP=true, LAUNCH_EXTRA="..." (extra launch arguments, e.g. for the M4 fault runs)
WS=${WS:-$HOME/autonomous_vehicle_ws}
GUI=${GUI:-false}
CONTROLLERS=${CONTROLLERS-"mpc"}
ROADS=${ROADS-"curve_speed_3 blocked_lane_3"}
TRAFFIC=${TRAFFIC-"slow_lead_free_1 cut_in_2 hard_brake_1"}
cd "$WS" || exit 1
# one run at a time: two copies share one ROS graph and kill each other's Gazebo (M3b, first attempt)
exec 9> "/tmp/av_phase9_validation_${USER}.lock"
if ! flock -n 9; then
  echo "ERROR: another run_phase9_validation.sh of $USER is running"
  exit 1
fi
if pgrep -u "$USER" -f "gz sim" > /dev/null; then
  echo "ERROR: a Gazebo instance of $USER is running (stop it first):"
  pgrep -u "$USER" -af "gz sim"
  exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash && source install/setup.bash
CASADI_PLUGIN=$(find "$HOME/opt" -name 'libcasadi_nlpsol_ipopt.so' -print -quit 2>/dev/null)
METIS_LIB=$(find "$HOME/opt" -name 'libmetis.so*' -print -quit 2>/dev/null)
if [ -z "$CASADI_PLUGIN" ] || [ -z "$METIS_LIB" ]; then
  echo "ERROR: CasADi IPOPT plugin or libmetis not found under $HOME/opt"
  exit 1
fi
export LD_LIBRARY_PATH="$(dirname "$CASADI_PLUGIN"):$(dirname "$METIS_LIB"):${LD_LIBRARY_PATH:-}"
set -u
OUT=docs/results
LOGS=/tmp/av_phase9_runs
mkdir -p "$OUT" "$LOGS"
SHARE=$(ros2 pkg prefix av_simulation)/share/av_simulation
P=$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml
TAG=${TAG:-phase9_m3}
POSE_AGE_COMP=${POSE_AGE_COMP:-true}
LAUNCH_EXTRA=${LAUNCH_EXTRA:-}
CSV="$OUT/${TAG}_gazebo.csv"
SAFE="$OUT/${TAG}_safety.csv"
rm -f "$CSV"
echo "road,controller,planner_resets,planner_failures_in_run,plans_in,forwarded,timer_checks,vetoed,veto_in_run,veto_check,veto_where,veto_time,stop_v0,stop_length,validate_ms_median,validate_ms_p99,validate_ms_max,plan_in_age_ms_median,plan_in_age_ms_max,controller_stops" > "$SAFE"

run() {   # $1 scenario file, $2 controller, $3.. extra launch arguments
  local file=$1 ctrl=$2; shift 2
  local sc; sc=$(basename "$file" .yaml)
  local tag="${ctrl}_${sc}"
  local sstats="/tmp/av_phase9_safety_${tag}.yaml" cstats="/tmp/av_phase9_ctrl_${tag}.yaml"
  echo "--- $sc  controller=$ctrl  (validator on)"
  rm -f "$sstats" "$cstats"
  pkill -u "$USER" -f "gz sim" 2>/dev/null; sleep 2
  ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true \
    -p road_file:="$file" -p csv:="$CSV" -p extended:=true -p label:="${ctrl}_safety" --params-file "$P" \
    > "$LOGS/${tag}_monitor.log" 2>&1 &
  local MON=$!
  sleep 2
  # shellcheck disable=SC2086
  setsid ros2 launch av_simulation sim.launch.py road_scenario:="$file" rviz:="$GUI" gui:="$GUI" \
    controller:="$ctrl" tracking_stats:="$cstats" model_delay:=0.0 model_speed_tau:=0.0 \
    pose_age_compensation:="$POSE_AGE_COMP" safety:=true safety_stats:="$sstats" "$@" $LAUNCH_EXTRA \
    > "$LOGS/${tag}_launch.log" 2>&1 &
  local LPID=$!
  timeout 900 tail --pid="$MON" -f /dev/null || { echo "  monitor timed out"; kill -INT "$MON" 2>/dev/null; sleep 2; }
  sleep 3
  # freeze the validator statistics BEFORE shutdown: nodes stop in arbitrary order, and a validator that
  # outlives the planner would (correctly) veto the stale plan during shutdown
  sleep 2; cp "$sstats" "$sstats.run" 2>/dev/null; sstats="$sstats.run"
  kill -INT -- -"$LPID" 2>/dev/null; sleep 6; kill -KILL -- -"$LPID" 2>/dev/null
  pkill -u "$USER" -f "gz sim" 2>/dev/null
  local N; N=$(grep -c "replanning from the measured state" "$LOGS/${tag}_launch.log")
  get() { awk -v k="$1:" '$1 == k {print $2}' "$2" 2>/dev/null; }
  # Did a veto / planner failure happen DURING the run (before the monitor's end-of-road line), or in the
  # seconds after it, while the car drives past the end of the mapped road (M3: cut_in_2)? Wall-clock log
  # stamps of the same machine are compared.
  stamp() { grep -m1 -E "$1" "$2" | sed -E 's/^.*\] \[([0-9]+\.[0-9]+)\].*$/\1/'; }
  local T_END T_VETO VIR=0 PF=0
  T_END=$(stamp "finished:" "$LOGS/${tag}_monitor.log")
  T_VETO=$(stamp "SAFETY VETO" "$LOGS/${tag}_launch.log")
  if [ -n "$T_VETO" ] && [ -n "$T_END" ]; then VIR=$(awk -v a="$T_VETO" -v b="$T_END" 'BEGIN {print (a <= b) ? 1 : 0}'); fi
  if [ -n "$T_END" ]; then
    PF=$(grep "planning failed" "$LOGS/${tag}_launch.log" | sed -E 's/^.*\] \[([0-9]+\.[0-9]+)\].*$/\1/' \
      | awk -v b="$T_END" '$1 <= b {n++} END {print n + 0}')
  fi
  echo "$sc,$ctrl,$N,$PF,$(get plans_in "$sstats"),$(get forwarded "$sstats"),$(get timer_checks "$sstats"),$(get vetoed "$sstats"),$VIR,$(get veto_check "$sstats"),$(get veto_where "$sstats"),$(get veto_time "$sstats"),$(get stop_v0 "$sstats"),$(get stop_length "$sstats"),$(get validate_ms_median "$sstats"),$(get validate_ms_p99 "$sstats"),$(get validate_ms_max "$sstats"),$(get plan_in_age_ms_median "$sstats"),$(get plan_in_age_ms_max "$sstats"),$(get stops "$cstats")" >> "$SAFE"
  grep -E "finished|duration|cross-track|tracking \(|clearance|traffic:|comfort:" "$LOGS/${tag}_monitor.log" \
    | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: //'
  echo "  validator: $(get plans_in "$sstats") plans in, $(get forwarded "$sstats") forwarded, $(get timer_checks "$sstats") timer checks, vetoed $(get vetoed "$sstats") ($(get veto_check "$sstats")); validate ms median $(get validate_ms_median "$sstats") p99 $(get validate_ms_p99 "$sstats") max $(get validate_ms_max "$sstats"); plan age at arrival median $(get plan_in_age_ms_median "$sstats") max $(get plan_in_age_ms_max "$sstats") ms"
  echo "  planner resets: $N; planner failures during the run: $PF; veto during the run: $VIR; controller stops: $(get stops "$cstats")"
  [ "$(get vetoed "$sstats")" = 1 ] && grep -m1 "SAFETY VETO" "$LOGS/${tag}_launch.log" | sed -E 's/^.*SAFETY VETO/  SAFETY VETO/'
  grep -q "control callback took" "$LOGS/${tag}_launch.log" && echo "  WARNING: control callback overran its period"
  grep -q "planning failed" "$LOGS/${tag}_launch.log" && echo "  WARNING: planner failures in $LOGS/${tag}_launch.log"
  [ -s "$sstats" ] || echo "  WARNING: no validator statistics written ($sstats)"
}

for ctrl in $CONTROLLERS; do
  for sc in $ROADS; do
    run "$SHARE/road_scenarios/$sc.yaml" "$ctrl"
  done
  for sc in $TRAFFIC; do
    run "$SHARE/traffic_scenarios/$sc.yaml" "$ctrl" margin_policy:=risk_aware dynamic_geometry:=boxes \
      emergency_stop:=true ca_when_braking:=true
  done
done
echo "=== done. Results: $WS/$CSV, $WS/$SAFE (full logs in $LOGS/)"

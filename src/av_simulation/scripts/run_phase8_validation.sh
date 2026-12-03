#!/usr/bin/env bash
# Phase 8 M4b validation: the three tracking controllers (Pure Pursuit, Stanley, MPC v2) in Gazebo on the
# same planner, on two road scenarios (Phase 4 planner) and three traffic scenarios (Phase 7 hybrid
# risk-aware planner, box geometry, planned emergency stop, CA prediction when braking).
# The vehicle drives and brakes on all four wheels (M4a fix); identified delay and speed lag are 0, so the
# controllers are told 0 (model_delay, model_speed_tau).
#   -> docs/results/phase8_m4_gazebo.csv        (road_run_monitor, extended: lag, robust cross-track)
#   -> docs/results/phase8_m4_gazebo_stats.csv  (controller node statistics, planner resets)
# Usage:  bash ~/autonomous_vehicle_ws/src/av_simulation/scripts/run_phase8_validation.sh
# Options: GUI=true, CONTROLLERS="pure_pursuit stanley mpc", ROADS="...", TRAFFIC="..." (empty = skip),
#          TAG=phase8_m4 (output file prefix), MONITOR_ARGS="-p estimate_errors:=true" (M4c diagnostic),
#          POSE_AGE_COMP=true (extrapolate the pose to now in the controller node, M4d)
WS=${WS:-$HOME/autonomous_vehicle_ws}
GUI=${GUI:-false}
CONTROLLERS=${CONTROLLERS-"pure_pursuit stanley mpc"}
ROADS=${ROADS-"curve_speed_3 blocked_lane_3"}
TRAFFIC=${TRAFFIC-"slow_lead_free_1 cut_in_2 hard_brake_1"}   # set empty to skip
cd "$WS" || exit 1
# ROS setup scripts read unset variables: source them BEFORE enabling `set -u`.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash && source install/setup.bash
# The MPC loads CasADi's IPOPT plugin at run time, which needs libmetis (built from source in Phase 6,
# under ~/opt). A non-interactive shell does not read ~/.bashrc, so the library path is set here from
# where the files actually are (first M4b run: the node died with "libmetis.so: cannot open").
CASADI_PLUGIN=$(find "$HOME/opt" -name 'libcasadi_nlpsol_ipopt.so' -print -quit 2>/dev/null)
METIS_LIB=$(find "$HOME/opt" -name 'libmetis.so*' -print -quit 2>/dev/null)
if [ -z "$CASADI_PLUGIN" ] || [ -z "$METIS_LIB" ]; then
  echo "ERROR: CasADi IPOPT plugin or libmetis not found under $HOME/opt (plugin: '$CASADI_PLUGIN', metis: '$METIS_LIB')"
  exit 1
fi
export LD_LIBRARY_PATH="$(dirname "$CASADI_PLUGIN"):$(dirname "$METIS_LIB"):${LD_LIBRARY_PATH:-}"
echo "CasADi plugins: $(dirname "$CASADI_PLUGIN"); METIS: $(dirname "$METIS_LIB")"
set -u
OUT=docs/results
LOGS=/tmp/av_phase8_runs
mkdir -p "$OUT" "$LOGS"
SHARE=$(ros2 pkg prefix av_simulation)/share/av_simulation
P=$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml
TAG=${TAG:-phase8_m4}
MONITOR_ARGS=${MONITOR_ARGS:-}
POSE_AGE_COMP=${POSE_AGE_COMP:-false}
CSV="$OUT/${TAG}_gazebo.csv"
STATS="$OUT/${TAG}_gazebo_stats.csv"
rm -f "$CSV"
echo "road,controller,resets,commands,stops,mpc_solves,mpc_fallbacks,solve_ms_median,solve_ms_p95,solve_ms_max,callback_ms_max,callback_overruns,perception_overrun,pose_age_comp,pose_age_ms_median,pose_age_ms_max" > "$STATS"

run() {   # $1 scenario file, $2 controller, $3.. extra launch arguments
  local file=$1 ctrl=$2; shift 2
  local sc; sc=$(basename "$file" .yaml)
  local tag="${ctrl}_${sc}" stats="/tmp/av_phase8_stats_${ctrl}_${sc}.yaml"
  echo "--- $sc  controller=$ctrl"
  rm -f "$stats"
  pkill -u "$USER" -f "gz sim" 2>/dev/null; sleep 2
  ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true \
    -p road_file:="$file" -p csv:="$CSV" -p extended:=true -p label:="$ctrl" $MONITOR_ARGS --params-file "$P" \
    > "$LOGS/${tag}_monitor.log" 2>&1 &
  local MON=$!
  sleep 2
  setsid ros2 launch av_simulation sim.launch.py road_scenario:="$file" rviz:="$GUI" gui:="$GUI" \
    controller:="$ctrl" tracking_stats:="$stats" model_delay:=0.0 model_speed_tau:=0.0 \
    pose_age_compensation:="$POSE_AGE_COMP" "$@" \
    > "$LOGS/${tag}_launch.log" 2>&1 &
  local LPID=$!
  timeout 900 tail --pid="$MON" -f /dev/null || { echo "  monitor timed out"; kill -INT "$MON" 2>/dev/null; sleep 2; }
  sleep 3   # let the controller node write its statistics once more
  kill -INT -- -"$LPID" 2>/dev/null; sleep 6; kill -KILL -- -"$LPID" 2>/dev/null
  pkill -u "$USER" -f "gz sim" 2>/dev/null
  local N; N=$(grep -c "replanning from the measured state" "$LOGS/${tag}_launch.log")
  local PO=0; grep -q "perception tick took" "$LOGS/${tag}_launch.log" && PO=1
  get() { awk -v k="$1:" '$1 == k {print $2}' "$stats" 2>/dev/null; }
  echo "$sc,$ctrl,$N,$(get commands),$(get stops),$(get mpc_solves),$(get mpc_fallbacks),$(get solve_ms_median),$(get solve_ms_p95),$(get solve_ms_max),$(get callback_ms_max),$(get callback_overruns),$PO,$(get pose_age_compensation),$(get pose_age_ms_median),$(get pose_age_ms_max)" >> "$STATS"
  grep -E "finished|duration|cross-track|tracking \(|vs ESTIMATE|clearance|traffic:|comfort:" "$LOGS/${tag}_monitor.log" \
    | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: //'
  echo "  planner resets: $N; controller: $(get commands) commands, $(get stops) stops, MPC fallbacks $(get mpc_fallbacks), solve ms p95 $(get solve_ms_p95) max $(get solve_ms_max), callback max $(get callback_ms_max) ms; pose age median $(get pose_age_ms_median) max $(get pose_age_ms_max) ms (compensated: $(get pose_age_compensation))"
  [ "$PO" = 1 ] && echo "  WARNING: perception overran its 100 ms budget"
  grep -q "control callback took" "$LOGS/${tag}_launch.log" && echo "  WARNING: control callback overran its period"
  grep -q "planning failed" "$LOGS/${tag}_launch.log" && echo "  WARNING: planner failures in $LOGS/${tag}_launch.log"
  [ -s "$stats" ] || echo "  WARNING: no controller statistics written ($stats)"
}

for ctrl in $CONTROLLERS; do
  echo "=== controller: $ctrl"
  for sc in $ROADS; do
    run "$SHARE/road_scenarios/$sc.yaml" "$ctrl"
  done
  for sc in $TRAFFIC; do
    run "$SHARE/traffic_scenarios/$sc.yaml" "$ctrl" margin_policy:=risk_aware dynamic_geometry:=boxes \
      emergency_stop:=true ca_when_braking:=true
  done
done
echo "=== done. Results: $WS/$CSV, $WS/$STATS (full logs in $LOGS/)"

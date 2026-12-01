#!/usr/bin/env bash
# Phase 6 M4 validation: the four traffic drives in Gazebo, without and with event-triggered
# trajectory refinement.  -> docs/results/phase6_m4_gazebo_{off,triggered}.csv
# Usage:  bash ~/autonomous_vehicle_ws/src/av_simulation/scripts/run_phase6_validation.sh
# Options: GUI=true (watch), MODES="off triggered always"
WS=${WS:-$HOME/autonomous_vehicle_ws}
GUI=${GUI:-false}
MODES=${MODES:-"off triggered"}
cd "$WS" || exit 1
# ROS setup scripts read unset variables: source them BEFORE enabling `set -u`.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash && source install/setup.bash
set -u
OUT=docs/results
LOGS=/tmp/av_phase6_runs
mkdir -p "$OUT" "$LOGS"
R=$(ros2 pkg prefix av_simulation)/share/av_simulation/traffic_scenarios
P=$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml

for MODE in $MODES; do
echo "=== Gazebo traffic runs, refine=$MODE (gui=$GUI)"
rm -f "$OUT/phase6_m4_gazebo_${MODE}.csv"
echo "road,resets" > "$OUT/phase6_m4_gazebo_resets_${MODE}.csv"
for sc in slow_lead_free_1 slow_lead_blocked_1 cut_in_2 hard_brake_1; do
  echo "--- $sc (refine=$MODE)"
  pkill -u "$USER" -f "gz sim" 2>/dev/null; sleep 2
  ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true \
    -p road_file:="$R/$sc.yaml" -p csv:="$OUT/phase6_m4_gazebo_${MODE}.csv" --params-file "$P" \
    > "$LOGS/${MODE}_${sc}_monitor.log" 2>&1 &
  MON=$!
  sleep 2
  setsid ros2 launch av_simulation sim.launch.py road_scenario:="$R/$sc.yaml" rviz:="$GUI" gui:="$GUI" refine:="$MODE" \
    > "$LOGS/${MODE}_${sc}_launch.log" 2>&1 &
  LPID=$!
  # wait for the monitor to finish by itself (end of road / stopped / time limit), max 15 min
  timeout 900 tail --pid="$MON" -f /dev/null || { echo "  monitor timed out"; kill -INT "$MON" 2>/dev/null; sleep 2; }
  kill -INT -- -"$LPID" 2>/dev/null; sleep 6; kill -KILL -- -"$LPID" 2>/dev/null
  pkill -u "$USER" -f "gz sim" 2>/dev/null
  N=$(grep -c "replanning from the measured state" "$LOGS/${MODE}_${sc}_launch.log")
  echo "$sc,$N" >> "$OUT/phase6_m4_gazebo_resets_${MODE}.csv"
  grep -E "finished|duration|clearance|traffic:|comfort:" "$LOGS/${MODE}_${sc}_monitor.log" \
    | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: //'
  echo "  replanning resets: $N"
  grep -E "refinement:" "$LOGS/${MODE}_${sc}_launch.log" | tail -1 | sed -E "s/.*refinement:/  refinement:/"
  if grep -q "planning failed" "$LOGS/${MODE}_${sc}_launch.log"; then
    echo "  WARNING: planner failures in $LOGS/${sc}_launch.log"
  fi
done
done
echo "=== done. Results in $WS/$OUT/  (full logs in $LOGS/)"

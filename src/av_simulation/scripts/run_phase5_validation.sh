#!/usr/bin/env bash
# Phase 5 M3 validation in one command:
#   1. traffic closed-loop benchmark (library)  -> docs/results/phase5_m3_traffic.csv
#   2. four Gazebo drives with moving traffic   -> docs/results/phase5_m3_gazebo.csv (+ _resets.csv)
# Usage:  bash ~/autonomous_vehicle_ws/src/av_simulation/scripts/run_phase5_validation.sh
# Options: GUI=true (watch), SKIP_BENCH=1
WS=${WS:-$HOME/autonomous_vehicle_ws}
GUI=${GUI:-false}
cd "$WS" || exit 1
# ROS setup scripts read unset variables: source them BEFORE enabling `set -u`.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash && source install/setup.bash
set -u
OUT=docs/results
LOGS=/tmp/av_phase5_runs
mkdir -p "$OUT" "$LOGS"
R=$(ros2 pkg prefix av_simulation)/share/av_simulation/traffic_scenarios
P=$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml

if [ "${SKIP_BENCH:-0}" != "1" ]; then
  echo "=== [1/2] traffic closed-loop benchmark (200 runs)"
  ros2 run av_local_planning traffic_benchmark --seeds 50 --csv "$OUT/phase5_m3_traffic.csv" | tail -10
fi

echo "=== [2/2] Gazebo traffic runs (gui=$GUI)"
rm -f "$OUT/phase5_m3_gazebo.csv"
echo "road,resets" > "$OUT/phase5_m3_gazebo_resets.csv"
for sc in slow_lead_free_1 slow_lead_blocked_1 cut_in_2 hard_brake_1; do
  echo "--- $sc"
  pkill -u "$USER" -f "gz sim" 2>/dev/null; sleep 2
  ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true \
    -p road_file:="$R/$sc.yaml" -p csv:="$OUT/phase5_m3_gazebo.csv" --params-file "$P" \
    > "$LOGS/${sc}_monitor.log" 2>&1 &
  MON=$!
  sleep 2
  setsid ros2 launch av_simulation sim.launch.py road_scenario:="$R/$sc.yaml" rviz:="$GUI" gui:="$GUI" \
    > "$LOGS/${sc}_launch.log" 2>&1 &
  LPID=$!
  # wait for the monitor to finish by itself (end of road / stopped / time limit), max 15 min
  timeout 900 tail --pid="$MON" -f /dev/null || { echo "  monitor timed out"; kill -INT "$MON" 2>/dev/null; sleep 2; }
  kill -INT -- -"$LPID" 2>/dev/null; sleep 6; kill -KILL -- -"$LPID" 2>/dev/null
  pkill -u "$USER" -f "gz sim" 2>/dev/null
  N=$(grep -c "replanning from the measured state" "$LOGS/${sc}_launch.log")
  echo "$sc,$N" >> "$OUT/phase5_m3_gazebo_resets.csv"
  grep -E "finished|duration|cross-track|clearance|traffic:" "$LOGS/${sc}_monitor.log" \
    | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: //'
  echo "  replanning resets: $N"
  if grep -q "planning failed" "$LOGS/${sc}_launch.log"; then
    echo "  WARNING: planner failures in $LOGS/${sc}_launch.log"
  fi
done
echo "=== done. Results in $WS/$OUT/  (full logs in $LOGS/)"

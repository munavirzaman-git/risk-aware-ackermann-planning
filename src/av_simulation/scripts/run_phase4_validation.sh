#!/usr/bin/env bash
# Phase 4 M4 validation in one command:
#   1. single-cycle Frenet benchmark      -> docs/results/phase4_m4_frenet_single.csv
#   2. closed-loop replanning benchmark   -> docs/results/phase4_m4_closed_loop.csv
#   3. four Gazebo road runs (monitor + simulation, one after another)
#                                         -> docs/results/phase4_m4_gazebo.csv
#                                            docs/results/phase4_m4_gazebo_resets.csv
# Usage (from anywhere):
#   bash ~/autonomous_vehicle_ws/src/av_simulation/scripts/run_phase4_validation.sh
# Options (environment variables):
#   GUI=true     show Gazebo and RViz (default: false, faster on a shared server)
#   SKIP_BENCH=1 skip steps 1-2
# Note: between runs it stops any of YOUR OWN leftover "gz sim" processes.
WS=${WS:-$HOME/autonomous_vehicle_ws}
GUI=${GUI:-false}
cd "$WS" || exit 1
# ROS setup scripts read unset variables, so they must be sourced BEFORE enabling `set -u`.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash && source install/setup.bash
set -u
OUT=docs/results
LOGS=/tmp/av_phase4_runs
mkdir -p "$OUT" "$LOGS"
R=$(ros2 pkg prefix av_simulation)/share/av_simulation/road_scenarios
P=$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml

if [ "${SKIP_BENCH:-0}" != "1" ]; then
  echo "=== [1/3] single-cycle benchmark (50 seeds)"
  ros2 run av_local_planning frenet_benchmark --seeds 50 --csv "$OUT/phase4_m4_frenet_single.csv" | tail -10
  echo "=== [2/3] closed-loop benchmark (1,600 runs, several minutes)"
  ros2 run av_local_planning frenet_closed_loop --seeds 50 --csv "$OUT/phase4_m4_closed_loop.csv" 2>/dev/null | tail -22
fi

echo "=== [3/3] Gazebo road runs (gui=$GUI)"
rm -f "$OUT/phase4_m4_gazebo.csv"
echo "road,resets" > "$OUT/phase4_m4_gazebo_resets.csv"
for sc in straight_2 curve_speed_3 blocked_lane_3 both_blocked_2; do
  echo "--- $sc"
  pkill -u "$USER" -f "gz sim" 2>/dev/null; sleep 2
  ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true \
    -p road_file:="$R/$sc.yaml" -p csv:="$OUT/phase4_m4_gazebo.csv" --params-file "$P" \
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
  echo "$sc,$N" >> "$OUT/phase4_m4_gazebo_resets.csv"
  grep -E "finished|duration|cross-track|clearance" "$LOGS/${sc}_monitor.log" \
    | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: //'
  echo "  replanning resets: $N"
  if grep -q "planning failed" "$LOGS/${sc}_launch.log"; then
    echo "  WARNING: planner failures in $LOGS/${sc}_launch.log"
  fi
done
echo "=== done. Results in $WS/$OUT/  (full logs in $LOGS/)"

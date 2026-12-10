#!/bin/bash
# Run one CARLA scenario closed loop and print the ground-truth monitor summary.
#   tools/carla/run_carla_scenario.sh <name> [extra sim.launch.py args]
#   e.g. tools/carla/run_carla_scenario.sh straight_2
#        tools/carla/run_carla_scenario.sh cut_in_2 margin_policy:=risk_aware dynamic_geometry:=boxes \
#             emergency_stop:=true ca_when_braking:=true
# Needs: the CARLA server running, a Python with the carla wheel (venv with --system-site-packages) active,
# ROS + the workspace sourced, and src/av_simulation/carla_scenarios/ from make_carla_scenarios.py.
set -u
WS=${WS:-$HOME/autonomous_vehicle_ws}
cd "$WS" || exit 1
name=$1; shift
file="$WS/src/av_simulation/carla_scenarios/${name}.yaml"
[ -f "$file" ] || { echo "no $file (run tools/carla/make_carla_scenarios.py)"; exit 1; }
python3 -c "import carla" 2>/dev/null || { echo "this python has no carla module (activate the venv)"; exit 1; }
log=/tmp/av_carla_$USER; mkdir -p "$log"
exec 9> /tmp/av_carla_$USER.lock; flock -n 9 || { echo "another CARLA run is active"; exit 1; }
echo "--- $name (CARLA) $*"
setsid ros2 launch av_simulation sim.launch.py simulator:=carla road_scenario:="$file" rviz:=false \
  controller:=mpc safety:=true "$@" > "$log/$name.launch.log" 2>&1 9>&- &
LP=$!
sleep 3          # the bridge holds the world at t = 0 for 8 s, so the monitor sees the whole run
timeout 240 ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true -p road_file:="$file" \
  -p max_time:=150.0 --params-file "$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml" \
  > "$log/$name.monitor.log" 2>&1 9>&-
kill -INT -- -"$LP" 2>/dev/null; sleep 6; kill -KILL -- -"$LP" 2>/dev/null
grep -E "ego vehicle|wheelbase|Traceback|Error|error" "$log/$name.launch.log" | head -8 | sed 's/^/  launch: /'
grep -E "finished|collision|clearance" "$log/$name.monitor.log" | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: /  /'
echo "  logs: $log/$name.{launch,monitor}.log"

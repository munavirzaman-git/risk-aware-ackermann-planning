#!/usr/bin/env bash
# Phase 9 M4: Gazebo fault campaign. One run per fault: the validator between planner and MPC, the fault
# injector (fault_injector.py) in the plan / localization / perception paths, the fault switched on
# `fault_after` s after the first plan. Per run: detected? by which check, detection latency, true speed
# at the veto, time and distance to standstill, peak true deceleration (fault_injector), collisions and
# clearance (road_run_monitor, ground truth).
#   -> docs/results/${TAG}_faults.csv, docs/results/${TAG}_gazebo.csv
# Usage:  bash ~/autonomous_vehicle_ws/src/av_simulation/scripts/run_phase9_faults.sh
# Options: CAMPAIGN="F1:curve_speed_3:15 ..." (fault:scenario:fault_after[:launch_arg,launch_arg]),
#          TAG=phase9_m4, GUI=true
# F2 runs twice: as built through Phase 8 (the controller tracks a frozen pose), and with the controller's
# localization watchdog (odom_timeout:=0.3).
WS=${WS:-$HOME/autonomous_vehicle_ws}
GUI=${GUI:-false}
CAMPAIGN=${CAMPAIGN:-"F1:curve_speed_3:15 F2:curve_speed_3:15 F3:curve_speed_3:15 F4:slow_lead_free_1:15 F5:blocked_lane_3:15 F6:curve_speed_3:15 F7:hard_brake_1:1 F2:curve_speed_3:15:odom_timeout:=0.3"}
cd "$WS" || exit 1
exec 9> "/tmp/av_phase9_validation_${USER}.lock"   # shared with run_phase9_validation.sh: one at a time
if ! flock -n 9; then echo "ERROR: another Phase 9 run script of $USER is running"; exit 1; fi
if pgrep -u "$USER" -f "gz sim" > /dev/null; then
  echo "ERROR: a Gazebo instance of $USER is running (stop it first):"; pgrep -u "$USER" -af "gz sim"; exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash && source install/setup.bash
CASADI_PLUGIN=$(find "$HOME/opt" -name 'libcasadi_nlpsol_ipopt.so' -print -quit 2>/dev/null)
METIS_LIB=$(find "$HOME/opt" -name 'libmetis.so*' -print -quit 2>/dev/null)
if [ -z "$CASADI_PLUGIN" ] || [ -z "$METIS_LIB" ]; then echo "ERROR: CasADi IPOPT plugin or libmetis not found under $HOME/opt"; exit 1; fi
export LD_LIBRARY_PATH="$(dirname "$CASADI_PLUGIN"):$(dirname "$METIS_LIB"):${LD_LIBRARY_PATH:-}"
set -u
OUT=docs/results
LOGS=/tmp/av_phase9_faults
mkdir -p "$OUT" "$LOGS"
SHARE=$(ros2 pkg prefix av_simulation)/share/av_simulation
P=$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml
TAG=${TAG:-phase9_m4}
CSV="$OUT/${TAG}_gazebo.csv"
FCSV="$OUT/${TAG}_faults.csv"
rm -f "$CSV"
echo "fault,fault_name,scenario,fault_after,options,injected,t_fault,vetoed,veto_before_fault,veto_check,veto_where,detection_latency,v_at_veto,stopped,time_to_stop,distance_to_stop,peak_decel,planned_stop_length,collision_samples,min_clearance,plans_in,plans_changed" > "$FCSV"

for item in $CAMPAIGN; do
  IFS=: read -r fault sc after opts <<< "$item"
  opts=${opts:-}
  launch_opts=${opts//,/ }
  if [ -f "$SHARE/traffic_scenarios/$sc.yaml" ]; then
    file="$SHARE/traffic_scenarios/$sc.yaml"
    extra="margin_policy:=risk_aware dynamic_geometry:=boxes emergency_stop:=true ca_when_braking:=true"
  else
    file="$SHARE/road_scenarios/$sc.yaml"; extra=""
  fi
  tag="${fault}_${sc}${opts:+_${opts//[^a-zA-Z0-9]/_}}"
  fstats="/tmp/av_phase9_fault_${tag}.yaml" sstats="/tmp/av_phase9_fsafety_${tag}.yaml"
  rm -f "$fstats" "$sstats"
  echo "--- $fault on $sc (after $after s) ${opts}"
  pkill -u "$USER" -f "gz sim" 2>/dev/null; sleep 2
  ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true \
    -p road_file:="$file" -p csv:="$CSV" -p extended:=true -p label:="mpc_${fault}" --params-file "$P" \
    > "$LOGS/${tag}_monitor.log" 2>&1 &
  MON=$!
  sleep 2
  # shellcheck disable=SC2086
  setsid ros2 launch av_simulation sim.launch.py road_scenario:="$file" rviz:="$GUI" gui:="$GUI" \
    controller:=mpc model_delay:=0.0 model_speed_tau:=0.0 pose_age_compensation:=true \
    safety:=true safety_stats:="$sstats" fault:="$fault" fault_after:="$after" fault_stats:="$fstats" $extra $launch_opts \
    > "$LOGS/${tag}_launch.log" 2>&1 &
  LPID=$!
  timeout 300 tail --pid="$MON" -f /dev/null || { echo "  monitor timed out"; kill -INT "$MON" 2>/dev/null; sleep 2; }
  sleep 3
  cp "$fstats" "$fstats.run" 2>/dev/null; cp "$sstats" "$sstats.run" 2>/dev/null
  kill -INT -- -"$LPID" 2>/dev/null; sleep 6; kill -KILL -- -"$LPID" 2>/dev/null
  pkill -u "$USER" -f "gz sim" 2>/dev/null
  get() { awk -v k="$1:" '$1 == k {print $2}' "$2" 2>/dev/null; }
  F="$fstats.run"; S="$sstats.run"
  COLL=$(grep -oE "collision samples [0-9]+" "$LOGS/${tag}_monitor.log" | awk '{print $3}')
  CLR=$(grep -oE "min exact clearance [-0-9.na]+" "$LOGS/${tag}_monitor.log" | awk '{print $4}')
  echo "$fault,$(get fault_name "$F"),$sc,$after,${launch_opts:-none},$(get fault_injected "$F"),$(get t_fault "$F"),$(get vetoed "$F"),$(get veto_before_fault "$F"),$(get veto_check "$S"),$(get veto_where "$S"),$(get detection_latency "$F"),$(get v_at_veto "$F"),$(get stopped "$F"),$(get time_to_stop "$F"),$(get distance_to_stop "$F"),$(get peak_decel "$F"),$(get stop_length "$S"),$COLL,$CLR,$(get plans_in "$F"),$(get plans_changed "$F")" >> "$FCSV"
  grep -E "finished|duration|clearance|traffic:" "$LOGS/${tag}_monitor.log" | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: //'
  echo "  fault injected: $(get fault_injected "$F") at t=$(get t_fault "$F"); vetoed: $(get vetoed "$F") (before the fault: $(get veto_before_fault "$F")) by $(get veto_check "$S") at $(get veto_where "$S"), latency $(get detection_latency "$F") s"
  echo "  true speed at veto $(get v_at_veto "$F") m/s; stopped: $(get stopped "$F") after $(get time_to_stop "$F") s and $(get distance_to_stop "$F") m (planned stop $(get stop_length "$S") m); peak decel $(get peak_decel "$F") m/s^2"
  grep -m1 "SAFETY VETO" "$LOGS/${tag}_launch.log" | sed -E 's/^.*SAFETY VETO/  SAFETY VETO/'
  [ -s "$F" ] || echo "  WARNING: no fault statistics ($fstats)"
done
echo "=== done. Results: $WS/$FCSV, $WS/$CSV (full logs in $LOGS/)"

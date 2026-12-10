#!/bin/bash
# Record README / portfolio clips of the stack in CARLA (Phase 11 C4).
#   tools/carla/record_carla_media.sh                 all clips
#   CLIPS="overtake" tools/carla/record_carla_media.sh
# Writes docs/media/carla_<clip>.{mp4,gif,jpg}: chase camera | top-down camera (forward to the right),
# real time, 25 fps. Needs the CARLA server running and the carla venv active (see run_carla_scenario.sh).
set -u
WS=${WS:-$HOME/autonomous_vehicle_ws}
cd "$WS" || exit 1
CLIPS=${CLIPS:-"cut_in overtake hard_brake"}
RATE=25
GIF_FPS=${GIF_FPS:-10}
GIF_WIDTH=${GIF_WIDTH:-640}
WEATHER=${WEATHER:-ClearNoon}
TRAFFIC_ARGS="margin_policy:=risk_aware dynamic_geometry:=boxes emergency_stop:=true ca_when_braking:=true"
FR=/tmp/av_carla_media_$USER
python3 -c "import carla" 2>/dev/null || { echo "this python has no carla module (activate the venv)"; exit 1; }
command -v ffmpeg > /dev/null || { echo "ffmpeg missing"; exit 1; }
exec 9> /tmp/av_carla_$USER.lock; flock -n 9 || { echo "another CARLA run is active"; exit 1; }
for clip in $CLIPS; do
  case $clip in   # name, scenario, extra args, GIF window start and length [s]
    cut_in)     sc=cut_in_2;       args=$TRAFFIC_ARGS; w0=6;  wlen=14; stop=5.0 ;;
    overtake)   sc=blocked_lane_3; args="";            w0=0;  wlen=12; stop=5.0 ;;
    hard_brake) sc=hard_brake_1;   args=$TRAFFIC_ARGS; w0=8;  wlen=16; stop=60.0 ;;   # wait, then pass
    *) echo "unknown clip $clip"; continue ;;
  esac
  file="$WS/src/av_simulation/carla_scenarios/${sc}.yaml"
  out="$FR/$clip"; rm -rf "$out"; mkdir -p "$out"
  echo "--- $clip: $sc (CARLA, $WEATHER) $args"
  setsid ros2 launch av_simulation sim.launch.py simulator:=carla road_scenario:="$file" rviz:=false \
    controller:=mpc safety:=true media_cameras:=true media_dir:="$out" carla_weather:="$WEATHER" $args \
    > "$out/launch.log" 2>&1 9>&- &
  LP=$!
  sleep 3
  timeout 240 ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true -p road_file:="$file" \
    -p max_time:=150.0 -p stop_timeout:=$stop --params-file "$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml" \
    > "$out/monitor.log" 2>&1 9>&-
  kill -INT -- -"$LP" 2>/dev/null; sleep 6; kill -KILL -- -"$LP" 2>/dev/null
  grep -E "finished|clearance" "$out/monitor.log" | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: /  /'
  nc=$(ls "$out/chase" 2>/dev/null | wc -l); nt=$(ls "$out/top" 2>/dev/null | wc -l)
  echo "  frames: chase $nc, top $nt"
  [ "$nc" -gt 10 ] && [ "$nt" -gt 10 ] || { echo "  no frames: see $out/launch.log"; continue; }
  ffmpeg -loglevel error -y -framerate $RATE -pattern_type glob -i "$out/chase/*.jpg" \
    -framerate $RATE -pattern_type glob -i "$out/top/*.jpg" \
    -filter_complex "[1:v]transpose=1[t];[0:v][t]hstack=inputs=2,format=yuv420p[v]" -map "[v]" \
    -c:v libx264 -preset veryfast -crf 26 -movflags +faststart "docs/media/carla_${clip}.mp4"
  ffmpeg -loglevel error -y -ss 3 -i "docs/media/carla_${clip}.mp4" -frames:v 1 -q:v 3 "docs/media/carla_${clip}.jpg"
  ffmpeg -loglevel error -y -i "docs/media/carla_${clip}.mp4" -filter_complex \
    "trim=start=${w0}:duration=${wlen},setpts=PTS-STARTPTS,fps=${GIF_FPS},scale=${GIF_WIDTH}:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=full[p];[b][p]paletteuse=dither=none" \
    "docs/media/carla_${clip}.gif"
  echo "  wrote docs/media/carla_${clip}.{mp4,gif,jpg}: $(du -h docs/media/carla_${clip}.mp4 | cut -f1), $(du -h docs/media/carla_${clip}.gif | cut -f1)"
done
echo "=== done"

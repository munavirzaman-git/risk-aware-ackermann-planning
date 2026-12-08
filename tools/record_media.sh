#!/usr/bin/env bash
# Phase 10: record README media from real Gazebo runs.
# Each clip: one scenario launched headless with two cameras following the car (chase + top-down,
# av_description media_cameras:=true), frames saved by Gazebo, then encoded with ffmpeg into
#   docs/media/<clip>.mp4    chase | top side by side, the whole run, REAL TIME, 20 fps (H.264)
#   docs/media/<clip>.gif    the clip's key moment (window per clip below), real time, 12 fps
#   docs/media/<clip>.jpg    one still (top view) in the middle of that window
# (first version: 10 fps frames played at 4x in the GIF, i.e. one frame per 0.4 s: fast and jerky)
# Usage:  bash tools/record_media.sh                       (all clips below, ~15-20 min)
#         CLIPS="cut_in" bash tools/record_media.sh        (selected clips)
#         GIF_ONLY=1 bash tools/record_media.sh            (re-encode GIFs from docs/media/*.mp4)
# Needs ffmpeg. Frames are kept in /tmp/av_media_$USER/<clip>/ only with KEEP_FRAMES=1.
WS=${WS:-$HOME/autonomous_vehicle_ws}
CLIPS=${CLIPS:-"cut_in overtake hard_brake safe_stop parking u_turn"}
KEEP_FRAMES=${KEEP_FRAMES:-0}
RATE=${RATE:-20}       # camera frames per second of simulation
GIF_WIDTH=${GIF_WIDTH:-720}   # chase | top side by side; 900 px with scenery gave 6-14 MB GIFs
GIF_FPS=${GIF_FPS:-12}   # 12 fps, 96 colours, no dither: textured scenery made 15 fps GIFs ~16 MB
cd "$WS" || exit 1
# Look of the clips (visual only; planner, controller and collisions are the same either way):
#   SCENERY=true  car-shaped traffic, textured road, kerbs, trees, buildings (sim.launch.py scenery:=)
#   VISUAL=mesh   the Prius Hybrid mesh (Open Robotics, CC0 1.0), default when generated locally;
#   VISUAL=styled car-shaped ego built from primitives (default without the mesh)
#   ASSETS=DIR    CC0 photo textures + sky from tools/fetch_media_assets.py (default $WS/media_assets if it
#                 exists; empty = procedural textures)
SCENERY=${SCENERY:-true}
ASSETS=${ASSETS-$([ -d "$WS/media_assets" ] && echo "$WS/media_assets")}
if [ -f src/av_description/meshes/prius_hybrid/ATTRIBUTION.md ]; then VISUAL=${VISUAL:-mesh}; else VISUAL=${VISUAL:-styled}; fi
command -v ffmpeg > /dev/null || { echo "ERROR: ffmpeg not found (sudo apt install ffmpeg, or a static build in ~/bin)"; exit 1; }
exec 9> "/tmp/av_phase9_validation_${USER}.lock"   # shared with the validation scripts: one Gazebo at a time
# (background processes below get `9>&-`: a leftover child holding the lock blocked the next run)
flock -n 9 || { echo "ERROR: a Phase 9/10 run script of $USER is running"; exit 1; }
if pgrep -u "$USER" -f "gz sim" > /dev/null; then echo "ERROR: a Gazebo instance of $USER is running"; exit 1; fi
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash && source install/setup.bash
CASADI_PLUGIN=$(find "$HOME/opt" -name 'libcasadi_nlpsol_ipopt.so' -print -quit 2>/dev/null)
METIS_LIB=$(find "$HOME/opt" -name 'libmetis.so*' -print -quit 2>/dev/null)
export LD_LIBRARY_PATH="$(dirname "$CASADI_PLUGIN"):$(dirname "$METIS_LIB"):${LD_LIBRARY_PATH:-}"
set -u
SHARE=$(ros2 pkg prefix av_simulation)/share/av_simulation
P=$(ros2 pkg prefix av_core)/share/av_core/config/vehicle_params.yaml
TRAFFIC_ARGS="margin_policy:=risk_aware dynamic_geometry:=boxes emergency_stop:=true ca_when_braking:=true"
FR=/tmp/av_media_$USER
mkdir -p docs/media "$FR"

clip_def() {   # clip -> "scenario_file|launch args|GIF window start s|length s" (window in recorded time;
  # from the first recordings: cut-in ~10-16 s, pass of the parked car ~1-6 s, lead stop and pass ~18-32 s,
  # fault 12 s after the first plan; override with WINDOW="start len")
  case $1 in
    cut_in)     echo "$SHARE/traffic_scenarios/cut_in_2.yaml|$TRAFFIC_ARGS controller:=mpc safety:=true|6|14" ;;
    hard_brake) echo "$SHARE/traffic_scenarios/hard_brake_1.yaml|$TRAFFIC_ARGS controller:=mpc safety:=true|18|16" ;;
    overtake)   echo "$SHARE/road_scenarios/blocked_lane_3.yaml|controller:=mpc safety:=true|0|12" ;;
    safe_stop)  echo "$SHARE/road_scenarios/curve_speed_3.yaml|controller:=mpc safety:=true fault:=F1 fault_after:=12|8|15" ;;
    # Hybrid A* (Phase 3) driven by global_path_follower.py: forward and reverse; overview camera
    parking)    echo "$SHARE/scenarios/parking_7.yaml|follow_global_path:=true|3|32" ;;
    u_turn)     echo "$SHARE/scenarios/u_turn_2.yaml|follow_global_path:=true|3|36" ;;
    *) return 1 ;;
  esac
}

for clip in $CLIPS; do
  def=$(clip_def "$clip") || { echo "unknown clip $clip"; continue; }
  IFS='|' read -r file args w0 wlen <<< "$def"
  if [ -n "${WINDOW:-}" ]; then read -r w0 wlen <<< "$WINDOW"; fi
  if [[ "$file" == */scenarios/* ]]; then kind=scenario; view=overview; else kind=road; view=top; fi
  if [ "${GIF_ONLY:-0}" = 1 ]; then   # re-encode the GIF from the committed MP4 (no simulation)
    [ -f "docs/media/${clip}.mp4" ] || { echo "--- $clip: no docs/media/${clip}.mp4"; continue; }
    ffmpeg -loglevel error -y -i "docs/media/${clip}.mp4" -filter_complex \
      "trim=start=${w0}:duration=${wlen},setpts=PTS-STARTPTS,fps=${GIF_FPS},scale=${GIF_WIDTH}:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96:stats_mode=full[p];[b][p]paletteuse=dither=none" \
      "docs/media/${clip}.gif"
    echo "--- $clip: GIF from MP4 ${w0}-$(( w0 + wlen )) s: $(du -h "docs/media/${clip}.gif" | cut -f1)"
    continue
  fi
  out="$FR/$clip"; rm -rf "$out"; mkdir -p "$out/chase" "$out/$view"
  echo "--- $clip: $(basename "$file") $args"
  pkill -u "$USER" -f "gz sim" 2>/dev/null; sleep 2
  if [ "$kind" = road ]; then
    ros2 run av_simulation road_run_monitor.py --ros-args -p use_sim_time:=true -p road_file:="$file" \
      --params-file "$P" > "$out/monitor.log" 2>&1 9>&- &
    MON=$!
    sleep 2
    scen_arg="road_scenario:=$file"
  else
    scen_arg="scenario:=$file"
  fi
  # shellcheck disable=SC2086
  setsid ros2 launch av_simulation sim.launch.py "$scen_arg" rviz:=false gui:=false \
    model_delay:=0.0 model_speed_tau:=0.0 pose_age_compensation:=true \
    media_cameras:=true media_dir:="$out" media_rate:="$RATE" scenery:="$SCENERY" visual:="$VISUAL" \
    media_assets:="$ASSETS" \
    $args > "$out/launch.log" 2>&1 9>&- &
  LPID=$!
  # Gazebo renders a camera only while something subscribes to its topic (saving frames alone does not
  # count: first attempt saved 0 frames). A ROS bridge for the two image topics is that subscriber.
  ros2 run ros_gz_bridge parameter_bridge \
    /media/chase@sensor_msgs/msg/Image[gz.msgs.Image /media/top@sensor_msgs/msg/Image[gz.msgs.Image /media/overview@sensor_msgs/msg/Image[gz.msgs.Image \
    --ros-args -p use_sim_time:=true > "$out/bridge.log" 2>&1 9>&- &
  BR=$!
  ( sleep 25; gz topic -l 2>/dev/null | grep media > "$out/gz_topics.txt" ) 9>&- &
  if [ "$kind" = road ]; then
    timeout 600 tail --pid="$MON" -f /dev/null || { echo "  monitor timed out"; kill -INT "$MON" 2>/dev/null; }
  else   # Hybrid A* drive: until the follower reports the goal (or 4 min)
    for _ in $(seq 240); do grep -q "goal reached" "$out/launch.log" && break; sleep 1; done
    sleep 3
    grep -E "path:|goal reached" "$out/launch.log" | sed -E 's/^.*\]: /  /'
    grep -q "goal reached" "$out/launch.log" || echo "  WARNING: goal not reached (see $out/launch.log)"
  fi
  kill -INT "$BR" 2>/dev/null; sleep 1; kill -KILL "$BR" 2>/dev/null; pkill -u "$USER" -f "parameter_bridge /media" 2>/dev/null
  sleep 2
  kill -INT -- -"$LPID" 2>/dev/null; sleep 6; kill -KILL -- -"$LPID" 2>/dev/null
  pkill -u "$USER" -f "gz sim" 2>/dev/null
  [ "$kind" = road ] && grep -E "finished|collision" "$out/monitor.log" | sed -E 's/^\[INFO\] \[[0-9.]+\] \[road_run_monitor\]: /  /'
  n_chase=$(find "$out/chase" -type f | wc -l); n_top=$(find "$out/$view" -type f | wc -l)
  echo "  frames: chase $n_chase, top $n_top"
  if [ "$n_chase" -lt 20 ] || [ "$n_top" -lt 20 ]; then
    echo "  WARNING: too few frames. Gazebo media topics seen: $(tr '\n' ' ' < "$out/gz_topics.txt" 2>/dev/null)"
    echo "  logs: $out/launch.log, $out/bridge.log"; continue
  fi
  # Gazebo numbers frames without zero padding: renumber in natural order for ffmpeg
  for cam in chase "$view"; do
    python3 - "$out/$cam" <<'PY'
import os, re, sys
d = sys.argv[1]
fs = sorted(os.listdir(d), key=lambda f: [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', f)])
for i, f in enumerate(fs):
    ext = os.path.splitext(f)[1]
    os.rename(os.path.join(d, f), os.path.join(d, f'{i:06d}{ext}'))
PY
  done
  ext=$(ls "$out/chase" | head -1); ext=${ext##*.}
  n=$(( n_chase < n_top ? n_chase : n_top ))
  # side by side; RATE frames per second of simulation time -> played back in real time
  ffmpeg -loglevel error -y -framerate "$RATE" -i "$out/chase/%06d.$ext" -framerate "$RATE" -i "$out/$view/%06d.$ext" \
    -filter_complex "[0][1]hstack=inputs=2[v]" -map "[v]" -frames:v "$n" \
    -r "$RATE" -c:v libx264 -preset veryfast -crf "${CRF:-26}" -pix_fmt yuv420p "docs/media/${clip}.mp4"
  # GIF: the key moment only, real time (a whole run would be tens of MB)
  last=$(( n / RATE )); [ "$w0" -ge "$last" ] && w0=0
  [ $(( w0 + wlen )) -gt "$last" ] && wlen=$(( last - w0 ))
  ffmpeg -loglevel error -y -framerate "$RATE" -i "$out/chase/%06d.$ext" -framerate "$RATE" -i "$out/$view/%06d.$ext" \
    -filter_complex "[0][1]hstack=inputs=2,trim=start=${w0}:duration=${wlen},setpts=PTS-STARTPTS,fps=${GIF_FPS},scale=${GIF_WIDTH}:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96:stats_mode=full[p];[b][p]paletteuse=dither=none" \
    "docs/media/${clip}.gif"
  still=$(( (w0 * 2 + wlen) * RATE / 2 )); [ "$still" -ge "$n_top" ] && still=$(( n_top / 2 ))
  ffmpeg -loglevel error -y -i "$out/$view/$(printf '%06d' "$still").$ext" -q:v 3 "docs/media/${clip}.jpg"
  echo "  wrote docs/media/${clip}.{mp4,gif,jpg}: $(du -h "docs/media/${clip}.mp4" | cut -f1), $(du -h "docs/media/${clip}.gif" | cut -f1)"
  [ "$KEEP_FRAMES" = 1 ] || rm -rf "$out/chase" "$out/$view"
done
echo "=== done: docs/media/"

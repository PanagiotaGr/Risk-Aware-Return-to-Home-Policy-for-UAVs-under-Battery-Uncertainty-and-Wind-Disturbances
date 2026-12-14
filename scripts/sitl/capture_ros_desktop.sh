#!/usr/bin/env bash
# Capture only actual X11 Gazebo and RViz2 windows. No generated flight footage.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
MODE="${1:-lab}"
case "$MODE" in lab|flight) ;; *) exit 2 ;; esac
: "${DISPLAY:?Run inside xvfb-run or a dedicated X11 display}"
OUT="${MEDIA_OUTPUT:-$ROOT/results/ros2-video/$MODE}"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
[[ ! -e "$OUT/desktop.mkv" && ! -e "$OUT/evidence" ]] || { echo "Use a fresh output directory"; exit 2; }
for cmd in ffmpeg ffprobe wmctrl openbox; do command -v "$cmd" >/dev/null; done
export QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1
export SLAM_GUI=1 SLAM_RVIZ=true SITL_GUI=1
export SITL_RVIZ=false
git rev-parse HEAD > "$OUT/revision.txt"
wm_pid= recorder_pid= experiment_pid=
cleanup() {
  for pid in "$experiment_pid" "$recorder_pid" "$wm_pid"; do
    [[ -z "$pid" ]] || kill -TERM "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
openbox > "$OUT/openbox.log" 2>&1 &
wm_pid=$!
sleep 2
ffmpeg -nostdin -loglevel warning -f x11grab -framerate 12 -video_size 1600x900 \
  -i "$DISPLAY" -an -c:v libx264 -preset ultrafast -crf 26 -threads 2 -pix_fmt yuv420p \
  -t 600 "$OUT/desktop.mkv" > "$OUT/ffmpeg.log" 2>&1 &
recorder_pid=$!
SECONDS=0
sleep 1
if [[ "$MODE" == lab ]]; then
  RESULT_DIR="$OUT/evidence" bash scripts/sitl/slam_lab.sh > "$OUT/experiment.log" 2>&1 &
else
  FLIGHT_SLAM_OUTPUT="$OUT/evidence" bash scripts/sitl/flight_slam_capture.sh > "$OUT/experiment.log" 2>&1 &
fi
experiment_pid=$!
both_since=-1
best_start=-1
best_duration=0
early=0
while kill -0 "$experiment_pid" 2>/dev/null; do
  if ! kill -0 "$recorder_pid" 2>/dev/null; then early=1; fi
  windows="$(wmctrl -l || true)"
  printf '%s\n%s\n' "$SECONDS" "$windows" >> "$OUT/windows.log"
  gz_id="$(awk 'tolower($0) ~ /gazebo/ {print $1; exit}' <<< "$windows")"
  rviz_id="$(awk 'tolower($0) ~ /rviz/ {print $1; exit}' <<< "$windows")"
  if [[ -n "$gz_id" && -n "$rviz_id" && "$gz_id" != "$rviz_id" ]]; then
    for id in "$gz_id" "$rviz_id"; do
      wmctrl -ir "$id" -b remove,maximized_vert,maximized_horz || true
    done
    wmctrl -ir "$gz_id" -e 0,0,20,790,830 || true
    wmctrl -ir "$rviz_id" -e 0,800,20,790,830 || true
    if (( both_since < 0 )); then both_since=$SECONDS; fi
    if (( SECONDS - both_since > best_duration )); then
      best_start=$both_since
      best_duration=$((SECONDS - both_since))
    fi
  else
    both_since=-1
  fi
  sleep 1
done
status=0
wait "$experiment_pid" || status=$?
experiment_pid=
if ! kill -0 "$recorder_pid" 2>/dev/null; then early=1; fi
kill -INT "$recorder_pid" 2>/dev/null || true
wait "$recorder_pid" || true
recorder_pid=
printf 'experiment_exit=%s\ncapture_early=%s\nboth_windows_seconds=%s\n' "$status" "$early" "$best_duration" > "$OUT/capture-status.txt"
[[ "$status" == 0 && "$early" == 0 && "$best_duration" -ge 5 && -s "$OUT/desktop.mkv" ]] || exit 1
if [[ "$MODE" == lab ]]; then
  PROBE="$OUT/evidence/probe.json"
else
  PROBE="$OUT/evidence/perception.json"
  grep -Fxq 'flight=0' "$OUT/evidence/status.txt"
  grep -Fxq 'perception=0' "$OUT/evidence/status.txt"
  find "$OUT/evidence/flight" -name telemetry.jsonl -size +0c -print -quit | grep -q .
fi
python3 - "$PROBE" <<'PY'
import json
import sys
with open(sys.argv[1]) as file:
    report = json.load(file)
assert report["passed"] is True
assert report["max_cloud_points"] >= 100
PY
ffmpeg -nostdin -v error -i "$OUT/desktop.mkv" -map 0:v:0 -c copy -movflags +faststart "$OUT/candidate.mp4"
ffprobe -v error -select_streams v:0 -show_entries stream=codec_name,width,height -show_entries format=duration -of json "$OUT/candidate.mp4" > "$OUT/video-metadata.json"
# Short README preview from the actual interval where both windows were present.
clip_duration=$((best_duration < 15 ? best_duration : 15))
clip_start=$((best_start + best_duration - clip_duration))
ffmpeg -nostdin -v error -ss "$clip_start" -t "$clip_duration" -i "$OUT/candidate.mp4" \
  -filter_complex_threads 1 \
  -vf "fps=8,scale=1280:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse" \
  -loop 0 "$OUT/preview.gif"
python3 - "$OUT" "$MODE" <<'PY'
import hashlib
import json
import sys
from pathlib import Path
out = Path(sys.argv[1])
metadata = json.loads((out / "video-metadata.json").read_text())
assert metadata["streams"] and float(metadata["format"]["duration"]) >= 5
report = {
    "scope": "camera-equipped native RTL with concurrent SLAM observation" if sys.argv[2] == "flight" else "moving RGB-D laboratory fixture, not aircraft flight",
    "mode": sys.argv[2],
    "source_revision": (out / "revision.txt").read_text().strip(),
    "visual_review_required": True,
    "sha256": {name: hashlib.sha256((out / name).read_bytes()).hexdigest() for name in ("candidate.mp4", "preview.gif")},
}
(out / "media-manifest.json").write_text(json.dumps(report, indent=2) + "\n")
PY
echo "Real desktop capture candidate: $OUT; visual review required before README publication."

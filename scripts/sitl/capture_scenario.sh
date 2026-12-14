#!/usr/bin/env bash
# Record the actual Gazebo desktop during the strict SITL verifier.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SCENARIO="${1:-high_risk}"
if [[ "$SCENARIO" != high_risk ]]; then
  echo "Video verification currently supports high_risk only." >&2
  exit 2
fi
: "${DISPLAY:?An isolated X11 display is required (use xvfb-run).}"
for tool in ffmpeg ffprobe wmctrl openbox; do
  command -v "$tool" >/dev/null || { echo "Missing $tool" >&2; exit 2; }
done
mkdir -p "$ROOT_DIR/results/sitl/$SCENARIO"
if [[ -z "${RESULT_DIR:-}" ]]; then
  RESULT_DIR="$(mktemp -d "$ROOT_DIR/results/sitl/$SCENARIO/video.XXXXXX")"
fi
export RESULT_DIR
mkdir -p "$RESULT_DIR"
RAW="$RESULT_DIR/gazebo-desktop.mkv"
VIDEO="$RESULT_DIR/gazebo-flight-candidate.mp4"
if [[ -e "$RAW" || -e "$VIDEO" ]]; then
  echo "Capture already exists; choose a fresh RESULT_DIR." >&2
  exit 2
fi
export QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1
wm_pid= capture_pid= flight_pid=
cleanup() {
  for pid in "$flight_pid" "$capture_pid" "$wm_pid"; do
    if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
openbox >"$RESULT_DIR/window-manager.log" 2>&1 &
wm_pid=$!
ffmpeg -nostdin -loglevel warning -f x11grab -framerate 15 \
  -video_size 1280x720 -i "$DISPLAY" -t 420 -an \
  -c:v libx264 -preset ultrafast -crf 27 -threads 2 -pix_fmt yuv420p \
  "$RAW" >"$RESULT_DIR/capture.log" 2>&1 &
capture_pid=$!
sleep 2
if ! kill -0 "$capture_pid" 2>/dev/null; then
  echo "Desktop capture failed before launch." >&2
  exit 2
fi
SITL_GUI=1 REQUIRE_HOME_DISARM=true bash "$ROOT_DIR/scripts/sitl/verify_scenario.sh" "$SCENARIO" &
flight_pid=$!
window_seen=0
capture_early=0
while kill -0 "$flight_pid" 2>/dev/null; do
  if [[ "$window_seen" == 0 ]] && wmctrl -l | grep -qi gazebo; then
    window_seen=1
    wmctrl -l >"$RESULT_DIR/gazebo-windows.txt" || true
    wmctrl -r Gazebo -b add,maximized_vert,maximized_horz || true
  fi
  if ! kill -0 "$capture_pid" 2>/dev/null; then capture_early=1; fi
  sleep 1
done
flight_status=0
wait "$flight_pid" || flight_status=$?
flight_pid=
printf '%s\n' "$flight_status" >"$RESULT_DIR/flight-exit-code.txt"
if ! kill -0 "$capture_pid" 2>/dev/null; then capture_early=1; fi
kill -TERM "$capture_pid" 2>/dev/null || true
wait "$capture_pid" || true
capture_pid=
printf 'gazebo_window_seen=%s\ncapture_ended_early=%s\n' "$window_seen" "$capture_early" >"$RESULT_DIR/capture-status.txt"
if (( flight_status != 0 )); then exit "$flight_status"; fi
if (( window_seen == 0 || capture_early != 0 )) || [[ ! -s "$RAW" ]]; then
  echo "No complete GUI recording; do not publish a flight video." >&2
  exit 2
fi
found=0
for directory in "$RESULT_DIR"/evidence.*; do
  if [[ -s "$directory/telemetry.jsonl" ]]; then found=1; fi
done
if (( found == 0 )); then
  echo "No matching telemetry; do not publish a flight video." >&2
  exit 2
fi
TEMP="$RESULT_DIR/candidate.tmp.mp4"
ffmpeg -nostdin -loglevel error -i "$RAW" -map 0:v:0 -c copy \
  -movflags +faststart "$TEMP"
ffprobe -v error -select_streams v:0 -show_entries stream=width,height,codec_name \
  -show_entries format=duration -of json "$TEMP" >"$RESULT_DIR/video-metadata.json"
python3 - "$RESULT_DIR/video-metadata.json" <<'PYVIDEO'
import json
import sys
with open(sys.argv[1]) as stream:
    report = json.load(stream)
if not report.get("streams") or float(report["format"]["duration"]) <= 0:
    raise SystemExit("No valid video stream")
PYVIDEO
mv "$TEMP" "$VIDEO"
echo "Strict probe passed; inspect $VIDEO and matching telemetry before README publication."

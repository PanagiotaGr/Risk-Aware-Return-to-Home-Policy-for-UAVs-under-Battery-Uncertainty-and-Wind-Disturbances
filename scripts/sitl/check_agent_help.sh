#!/usr/bin/env bash
# Agent v2.4.3 intentionally returns 1 for its top-level help command.
set -euo pipefail

agent="$1"
log="$2"
status=0
"$agent" --help >"$log" 2>&1 || status=$?
cat "$log"
if [[ "$status" != "0" && "$status" != "1" ]] ||
   ! grep -Fq 'Available arguments (per transport):' "$log" ||
   ! grep -Fq 'udp4' "$log"; then
  echo "Agent help validation failed (exit $status)" >&2
  exit 1
fi

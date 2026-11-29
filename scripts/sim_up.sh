#!/usr/bin/env bash
# Start the RUA station in simulator mode, then our MuJoCo plant, in one terminal.
# Ctrl-C stops both. State: http://127.0.0.1:8792/state
set -euo pipefail
cd "$(dirname "$0")/.."
WORK=${WORK:-/tmp/rua-charger}
mkdir -p "$WORK" logs
PROFILE=${PROFILE:-so101-sim-only-no-real-arm}

uv run rua serve --local-only-no-remote-cameras --no-recording \
  --profile "$PROFILE" --work-directory "$WORK" > logs/station.log 2>&1 &
STATION=$!
trap 'kill $STATION 2>/dev/null; wait $STATION 2>/dev/null' EXIT

until grep -q "plant sockets are ready\|Simulator plant" logs/station.log 2>/dev/null; do
  kill -0 $STATION 2>/dev/null || { echo "station died:"; tail -20 logs/station.log; exit 1; }
  sleep 0.5
done
echo "station up (log: logs/station.log), starting sim plant"
uv run python sim/plant.py "$WORK" "$@"

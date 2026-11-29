#!/usr/bin/env bash
# Start the RUA station in simulator mode, then our MuJoCo plant, in one terminal.
# Ctrl-C stops both. State: http://127.0.0.1:$PORT/state
# Next to a real-arm station (which owns 8792): PORT=8794 bash scripts/sim_up.sh, then run
# clients with HEBBIAN_STATION_URL=http://127.0.0.1:8794 CHARGER_STATION_WORK=$WORK
set -euo pipefail
cd "$(dirname "$0")/.."
WORK=${WORK:-/tmp/rua-charger}
mkdir -p "$WORK" logs
PROFILE=${PROFILE:-so101-sim-only-no-real-arm}
PORT=${PORT:-8792}
MEDIA_PORT=${MEDIA_PORT:-$((PORT - 11))}       # 8792 -> 8781 (RUA's default pair)

uv run rua serve --local-only-no-remote-cameras --no-recording \
  --profile "$PROFILE" --work-directory "$WORK" \
  --http-address "127.0.0.1:$PORT" --media-address "127.0.0.1:$MEDIA_PORT" > logs/station_$PORT.log 2>&1 &
STATION=$!
trap 'kill $STATION 2>/dev/null; wait $STATION 2>/dev/null' EXIT

until grep -q "plant sockets are ready\|Simulator plant" logs/station_$PORT.log 2>/dev/null; do
  kill -0 $STATION 2>/dev/null || { echo "station died:"; tail -20 logs/station_$PORT.log; exit 1; }
  sleep 0.5
done
echo "station up (log: logs/station_$PORT.log), starting sim plant"
uv run python sim/plant.py "$WORK" "$@"

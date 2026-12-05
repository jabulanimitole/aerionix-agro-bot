#!/usr/bin/env bash
# Aerionix demo listener: starts the public demo automatically when someone presses
# "Request a live demo" on https://jabulanimitole.github.io/aerionix-agro-bot/
#
# Safety: it only ever runs ./start.sh --public (the request text is ignored), ignores requests
# while the demo is running, and stops the demo after DEMO_MINUTES (default 60).
# Reliability: if the connection to the alert service goes quiet for 2 minutes it reconnects,
# and it asks for any request sent while it was reconnecting, so none are lost.
TOPIC="${AERIONIX_TOPIC:-aerionix-demo-b564203d}"
DEMO_MINUTES="${DEMO_MINUTES:-60}"
APP_DIR="$(cd "$(dirname "$0")/.." && pwd)"
LOG_DIR="$APP_DIR/logs"; mkdir -p "$LOG_DIR"
PIDFILE="$LOG_DIR/demo.pid"
SINCE="$(date +%s)"          # only requests made after the listener started

running() { [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; }

start_demo() {
  if running; then echo "$(date +%H:%M:%S) request ignored: demo already running"; return; fi
  echo "$(date +%H:%M:%S) DEMO REQUESTED: starting the robot for $DEMO_MINUTES minutes"
  command -v notify-send >/dev/null && notify-send "Aerionix Agro-Bot" "Live demo requested. Starting the robot." || true
  "$APP_DIR/tools/publish_live.sh" starting >/dev/null 2>&1 &      # page shows "initialising" at once
  "$APP_DIR/start.sh" --public > "$LOG_DIR/demo.log" 2>&1 &
  echo $! > "$PIDFILE"
  ( sleep $((DEMO_MINUTES * 60)); if running; then
      echo "$(date +%H:%M:%S) demo time is up: stopping the robot"; kill -TERM "$(cat "$PIDFILE")"; fi ) &
}

stop_all() { running && kill -TERM "$(cat "$PIDFILE")"; exit 0; }
trap stop_all INT TERM

echo "Aerionix demo listener is on. Requests from the public page will start the robot."
echo "Leave this window open. Press Ctrl+C to stop listening (and stop any running demo)."
while true; do
  echo "$(date +%H:%M:%S) connected, waiting for demo requests..."
  # JSON stream: one line per event. ntfy sends a keepalive about every 45 s; if nothing at all
  # arrives for 120 s the connection is treated as dead and reopened.
  while IFS= read -r line; do
    case "$line" in
      *'"event":"message"'*)
        t=$(printf '%s' "$line" | grep -o '"time":[0-9]*' | head -n 1 | cut -d: -f2)
        [ -n "$t" ] && [ "$t" -ge "$SINCE" ] && SINCE=$((t + 1))
        start_demo ;;
    esac
  done < <(curl -sN --speed-time 120 --speed-limit 1 "https://ntfy.sh/$TOPIC/json?since=$SINCE")
  echo "$(date +%H:%M:%S) connection lost, reconnecting (missed requests will still be picked up)"
  sleep 3
done

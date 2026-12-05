#!/usr/bin/env bash
# Aerionix demo listener: starts the public demo automatically when someone presses
# "Request a live demo" on https://jabulanimitole.github.io/aerionix-agro-bot/
#
# It only ever runs ./start.sh --public (the request text is ignored), ignores requests while
# the demo is already running, and stops the demo after DEMO_MINUTES (default 60).
#   tools/demo_listener.sh            # run in a terminal, leave it open
TOPIC="${AERIONIX_TOPIC:-aerionix-demo-b564203d}"
DEMO_MINUTES="${DEMO_MINUTES:-60}"
APP_DIR="$(cd "$(dirname "$0")/.." && pwd)"
LOG_DIR="$APP_DIR/logs"; mkdir -p "$LOG_DIR"
PIDFILE="$LOG_DIR/demo.pid"

running() { [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; }

start_demo() {
  if running; then echo "$(date +%H:%M) request ignored: demo already running"; return; fi
  echo "$(date +%H:%M) demo requested: starting the robot for $DEMO_MINUTES minutes"
  command -v notify-send >/dev/null && notify-send "Aerionix Agro-Bot" "Live demo requested. Starting the robot." || true
  "$APP_DIR/start.sh" --public > "$LOG_DIR/demo.log" 2>&1 &
  echo $! > "$PIDFILE"
  ( sleep $((DEMO_MINUTES * 60)); if running; then
      echo "$(date +%H:%M) demo time is up: stopping the robot"; kill -TERM "$(cat "$PIDFILE")"; fi ) &
}

stop_all() { running && kill -TERM "$(cat "$PIDFILE")"; exit 0; }
trap stop_all INT TERM

echo "Aerionix demo listener is on. Requests from the public page will start the robot."
echo "Leave this window open. Press Ctrl+C to stop listening (and stop any running demo)."
while true; do
  # ntfy streams one line per request; blank lines are keep-alives
  curl -sN "https://ntfy.sh/$TOPIC/raw" | while IFS= read -r line; do
    [ -n "$line" ] && start_demo
  done
  sleep 5   # connection dropped: reconnect
done

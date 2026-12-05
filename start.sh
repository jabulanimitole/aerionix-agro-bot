#!/usr/bin/env bash
# Aerionix Agro-Bot: one-command launcher.
# Starts Gazebo (tomato field + robot), waits for it, starts the web server and opens the dashboard.
# Close everything with Ctrl+C in this terminal.
#
#   ./start.sh              # full demo on this computer
#   ./start.sh --public     # also open a public link and announce it on the GitHub page
#   AGRI_WS=/path/to/agri_ws ./start.sh

# Re-run this script in a clean environment so other ROS workspaces sourced in ~/.bashrc
# (e.g. a PARC competition workspace) cannot interfere with the tomato-field launch.
if [ -z "$AERIONIX_CLEAN_ENV" ]; then
  exec env -i HOME="$HOME" USER="$USER" LOGNAME="$LOGNAME" SHELL=/bin/bash LANG="${LANG:-C.UTF-8}" \
    DISPLAY="$DISPLAY" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
    XDG_SESSION_TYPE="$XDG_SESSION_TYPE" DBUS_SESSION_BUS_ADDRESS="$DBUS_SESSION_BUS_ADDRESS" \
    PATH=/usr/local/bin:/usr/bin:/bin AGRI_WS="$AGRI_WS" SSH_AUTH_SOCK="$SSH_AUTH_SOCK" AERIONIX_CLEAN_ENV=1 \
    bash "$0" "$@"
fi

AGRI_WS="${AGRI_WS:-$HOME/Downloads/agri_ws}"
APP_DIR="$(cd "$(dirname "$0")" && pwd)"
LOG_DIR="$APP_DIR/logs"
mkdir -p "$LOG_DIR"

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$AGRI_WS/install/setup.bash" || { echo "Cannot find $AGRI_WS/install/setup.bash"; exit 1; }

PUBLIC=0
[ "$1" = "--public" ] && PUBLIC=1

cleanup() {
  echo; echo "Stopping Aerionix Agro-Bot..."
  if [ -n "$TUNNEL_PID" ]; then
    kill "$TUNNEL_PID" 2>/dev/null
    "$APP_DIR/tools/publish_live.sh" offline || true
  fi
  [ -n "$SERVER_PID" ] && kill "$SERVER_PID" 2>/dev/null
  sleep 1
  [ -n "$SIM_PID" ] && kill "$SIM_PID" 2>/dev/null
  pkill -f "gz sim" 2>/dev/null
  pkill -f "parameter_bridge" 2>/dev/null
  pkill -f "image_bridge" 2>/dev/null
  echo "Done."
}
trap cleanup EXIT INT TERM

# leftovers from a previous run
pkill -f "web/server.py" 2>/dev/null
pkill -f "gz sim" 2>/dev/null
sleep 1

echo "[1/3] Starting Gazebo tomato field..."
ros2 launch tomato_farm_sim sim.launch.py > "$LOG_DIR/gazebo.log" 2>&1 &
SIM_PID=$!

# No blocking check here: the web server connects to Gazebo by itself as soon as it is up,
# and the dashboard shows "Waiting for Gazebo" until then.
echo "[2/3] Giving Gazebo a few seconds to open..."
sleep 5

echo "[3/3] Starting the Aerionix web server..."
cd "$APP_DIR" || exit 1
python3 web/server.py > "$LOG_DIR/server.log" 2>&1 &
SERVER_PID=$!
sleep 3
[ "$PUBLIC" = 1 ] || xdg-open "http://localhost:8000" > /dev/null 2>&1 || true

if [ "$PUBLIC" = 1 ]; then
  echo "[+] Opening a public link for judges..."
  cloudflared tunnel --url http://localhost:8000 > "$LOG_DIR/tunnel.log" 2>&1 &
  TUNNEL_PID=$!
  PUBLIC_URL=""
  for _ in $(seq 1 40); do
    PUBLIC_URL=$(grep -o 'https://[a-z0-9-]*\.trycloudflare\.com' "$LOG_DIR/tunnel.log" | head -n 1)
    [ -n "$PUBLIC_URL" ] && break
    sleep 1
  done
  if [ -n "$PUBLIC_URL" ]; then
    sleep 5   # give Cloudflare a moment before announcing the link
    "$APP_DIR/tools/publish_live.sh" "$PUBLIC_URL" || echo "  (could not publish the link to GitHub; share it by hand)"
    echo "  Public link: $PUBLIC_URL"
    echo "  Permanent page: https://jabulanimitole.github.io/aerionix-agro-bot/"
  else
    echo "  Could not open a public link; see $LOG_DIR/tunnel.log"
  fi
fi

echo
echo "  Aerionix Agro-Bot is running:  http://localhost:8000"
echo "  Logs: $LOG_DIR"
echo "  Press Ctrl+C here to stop everything."
wait "$SERVER_PID"

#!/usr/bin/env bash
# Aerionix Agro-Bot: one-command launcher.
# Starts Gazebo (tomato field + robot), waits for it, starts the web server and opens the dashboard.
# Close everything with Ctrl+C in this terminal.
#
#   ./start.sh              # full demo
#   AGRI_WS=/path/to/agri_ws ./start.sh

# Re-run this script in a clean environment so other ROS workspaces sourced in ~/.bashrc
# (e.g. a PARC competition workspace) cannot interfere with the tomato-field launch.
if [ -z "$AERIONIX_CLEAN_ENV" ]; then
  exec env -i HOME="$HOME" USER="$USER" LOGNAME="$LOGNAME" SHELL=/bin/bash LANG="${LANG:-C.UTF-8}" \
    DISPLAY="$DISPLAY" WAYLAND_DISPLAY="$WAYLAND_DISPLAY" XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
    XDG_SESSION_TYPE="$XDG_SESSION_TYPE" DBUS_SESSION_BUS_ADDRESS="$DBUS_SESSION_BUS_ADDRESS" \
    PATH=/usr/local/bin:/usr/bin:/bin AGRI_WS="$AGRI_WS" AERIONIX_CLEAN_ENV=1 \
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

cleanup() {
  echo; echo "Stopping Aerionix Agro-Bot..."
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

echo -n "[2/3] Waiting for the robot to come alive"
for _ in $(seq 1 90); do
  if timeout 2 ros2 topic echo --once /odom > /dev/null 2>&1; then echo " ready."; break; fi
  echo -n "."
  sleep 1
done

echo "[3/3] Starting the Aerionix web server..."
cd "$APP_DIR" || exit 1
python3 web/server.py > "$LOG_DIR/server.log" 2>&1 &
SERVER_PID=$!
sleep 3
xdg-open "http://localhost:8000" > /dev/null 2>&1 || true

echo
echo "  Aerionix Agro-Bot is running:  http://localhost:8000"
echo "  Logs: $LOG_DIR"
echo "  Press Ctrl+C here to stop everything."
wait "$SERVER_PID"
